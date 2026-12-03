"""Task 9.17: upload core (path sanitising, safe file creation, limits, expiry, tree check).

Everything runs under tmp_path with an injected uploads folder. The real data directory is never used.
"""
from __future__ import annotations

import os
import stat
from pathlib import Path

import pytest

from navtrace.importer.limits import ImportLimits
from navtrace.importer.uploads import (
    MAX_PATH_CHARS,
    UploadStore,
    is_upload_id,
    sanitize_relative_path,
)


class Clock:
    def __init__(self) -> None:
        self.now = 1_000_000.0

    def __call__(self) -> float:
        return self.now


@pytest.fixture()
def clock() -> Clock:
    return Clock()


@pytest.fixture()
def store(tmp_path: Path, clock: Clock) -> UploadStore:
    return UploadStore(tmp_path / "data" / "uploads", clock=clock)


def put(store: UploadStore, session, path: object, data: bytes = b"<mujoco/>", declared: int | None = None):
    w, issue = store.open_file(session, path, declared if declared is not None else len(data))
    if issue is not None:
        return None, issue
    assert w is not None
    bad = w.write(data)
    if bad is not None:
        return None, bad
    w.finish()
    return w.rel, None


def listing(root: Path) -> list[str]:
    return sorted(str(p.relative_to(root)) for p in root.rglob("*"))


# ------------------------------------------------------------------ path sanitising
@pytest.mark.parametrize("raw", ["robot.urdf", "meshes/a.stl", "a b/c.xml", "ünï/ç.xml", "x/y/z/w.obj", "a.b.c.xml", ".hidden.xml"])
def test_good_paths_are_kept(raw: str) -> None:
    assert sanitize_relative_path(raw) == (raw, None)


@pytest.mark.parametrize("raw,code", [
    (None, "path_empty"), (5, "path_empty"), ("", "path_empty"), ("/etc/passwd", "path_absolute"), ("//x/y.xml", "path_absolute"),
    ("C:/x.xml", "path_drive"), ("c:x.xml", "path_drive"), ("a\\b.xml", "path_backslash"), ("..\\x.xml", "path_backslash"),
    ("../x.xml", "path_traversal"), ("a/../b.xml", "path_traversal"), ("a/./b.xml", "path_traversal"), (".", "path_traversal"),
    ("..", "path_traversal"), ("a//b.xml", "path_empty_segment"), ("a/", "path_empty_segment"), ("a\x00b.xml", "path_control_char"),
    ("a\nb.xml", "path_control_char"), ("a\x7f.xml", "path_control_char"), ("a\u202eb.xml", "path_control_char"),
    ("a\u200bb.xml", "path_control_char"), ("x" * 256 + ".xml", "path_segment_too_long"), ("/".join(["d"] * 33) + "/f.xml", "path_too_deep"),
    (("a" * 100 + "/") * 11 + "f.xml", "path_too_long"),
])
def test_bad_paths_are_rejected_with_a_reason(raw: object, code: str) -> None:
    clean, issue = sanitize_relative_path(raw)
    assert clean is None and issue is not None and issue.code == code and issue.reason
    assert len(issue.path) <= 200 and issue.field == "path"


def test_path_length_limit_is_exact() -> None:
    head = ("a" * 100 + "/") * 9
    ok = head + "b" * (MAX_PATH_CHARS - len(head) - 4) + ".xml"
    assert len(ok) == MAX_PATH_CHARS and sanitize_relative_path(ok)[1] is None
    assert sanitize_relative_path(ok + "x")[1].code == "path_too_long"  # type: ignore[union-attr]


def test_upload_ids_are_validated() -> None:
    assert is_upload_id("0" * 32) and is_upload_id("a1" * 16)
    for bad in ("", "0" * 31, "0" * 33, "G" * 32, "A" * 32, "../" + "0" * 29, None, 5):
        assert not is_upload_id(bad)


# ------------------------------------------------------------------ writing files
def test_a_file_is_stored_as_a_private_regular_file(store: UploadStore, tmp_path: Path) -> None:
    s = store.create()
    assert put(store, s, "meshes/part.obj", b"v 0 0 0\n")[0] == "meshes/part.obj"
    f = s.root / "meshes" / "part.obj"
    st = os.lstat(f)
    assert stat.S_ISREG(st.st_mode) and stat.S_IMODE(st.st_mode) == 0o600 and f.read_bytes() == b"v 0 0 0\n"
    assert s.files == {"meshes/part.obj": 8} and s.total_bytes == 8
    assert s.root.parent == (tmp_path / "data" / "uploads").resolve() and s.root.name == s.upload_id


def test_only_the_upload_folder_is_written(store: UploadStore, tmp_path: Path) -> None:
    data = tmp_path / "data"
    s = store.create()
    before = set(listing(tmp_path))
    put(store, s, "a/b/c.xml")
    put(store, s, "../evil.xml")
    put(store, s, "/abs.xml")
    added = set(listing(tmp_path)) - before
    prefix = f"data/uploads/{s.upload_id}"
    assert added == {f"{prefix}/a", f"{prefix}/a/b", f"{prefix}/a/b/c.xml"}
    assert not (data / "evil.xml").exists() and not (tmp_path / "evil.xml").exists()


@pytest.mark.parametrize("path", ["tool.py", "run.sh", "lib.so", "x.dll", "x.dylib", "noext", "notes.txt", "a/b.zip", "x.mjz"])
def test_other_file_types_are_not_stored(store: UploadStore, path: str) -> None:
    s = store.create()
    rel, issue = put(store, s, path)
    assert rel is None and issue is not None and issue.code == "type_not_read" and "not stored" in issue.reason
    assert listing(s.root) == [] and s.rejected[-1]["code"] == "type_not_read"


@pytest.mark.parametrize("path", ["a.XML", "a.Urdf", "m.STL", "t.PNG", "t.jpg", "t.jpeg", "m.obj"])
def test_model_mesh_and_texture_names_are_stored_so_the_preflight_can_judge_them(store: UploadStore, path: str) -> None:
    s = store.create()
    assert put(store, s, path)[1] is None


# ------------------------------------------------------------------ duplicates and clashes
def test_the_same_path_twice_is_rejected(store: UploadStore) -> None:
    s = store.create()
    assert put(store, s, "a.xml", b"first")[1] is None
    rel, issue = put(store, s, "a.xml", b"second")
    assert issue is not None and issue.code == "duplicate_path"
    assert (s.root / "a.xml").read_bytes() == b"first" and s.files == {"a.xml": 5}


@pytest.mark.parametrize("second", ["ROBOT.XML", "Robot.xml", "robot.XML"])
def test_case_insensitive_duplicate_is_rejected(store: UploadStore, second: str) -> None:
    s = store.create()
    put(store, s, "robot.xml", b"first")
    rel, issue = put(store, s, second, b"second")
    assert issue is not None and issue.code == "duplicate_path_case" and "robot.xml" in issue.reason
    assert (s.root / "robot.xml").read_bytes() == b"first" and sorted(os.listdir(s.root)) == ["robot.xml"]


def test_unicode_equivalent_names_are_duplicates(store: UploadStore) -> None:
    s = store.create()
    put(store, s, "caf\u00e9.xml")  # precomposed
    assert put(store, s, "cafe\u0301.xml")[1].code.startswith("duplicate_path")  # type: ignore[union-attr]


def test_a_path_cannot_be_both_file_and_folder(store: UploadStore) -> None:
    s = store.create()
    put(store, s, "model.xml")
    assert put(store, s, "model.xml/inner.xml")[1].code == "path_under_file"  # type: ignore[union-attr]
    assert put(store, s, "MODEL.XML/inner.xml")[1].code == "path_under_file"  # type: ignore[union-attr]
    s2 = store.create()
    put(store, s2, "dir.xml/x.xml")
    assert put(store, s2, "DIR.xml")[1].code == "path_is_folder"  # type: ignore[union-attr]
    assert put(store, s2, "dir.xml")[1].code == "path_is_folder"  # type: ignore[union-attr]


# ------------------------------------------------------------------ limits
def test_file_size_limit_is_enforced_while_streaming_and_leaves_no_partial_file(tmp_path: Path, clock: Clock) -> None:
    st = UploadStore(tmp_path / "up", ImportLimits(max_file_bytes=10), clock=clock)
    s = st.create()
    w, issue = st.open_file(s, "big.xml", None)  # no declared size
    assert w is not None and issue is None
    assert w.write(b"123456") is None
    bad = w.write(b"789012")
    assert bad is not None and bad.code == "file_too_large"
    assert listing(s.root) == [] and s.files == {} and s.total_bytes == 0
    assert put(st, s, "big.xml", b"ok")[1] is None, "the reserved name is free again"


def test_declared_size_over_the_limit_is_refused_before_any_byte_is_read(tmp_path: Path, clock: Clock) -> None:
    st = UploadStore(tmp_path / "up", ImportLimits(max_file_bytes=10), clock=clock)
    s = st.create()
    w, issue = st.open_file(s, "big.xml", 11)
    assert w is None and issue is not None and issue.code == "file_too_large" and listing(s.root) == []
    assert st.open_file(s, "ok.xml", 10)[1] is None


def test_total_size_limit(tmp_path: Path, clock: Clock) -> None:
    st = UploadStore(tmp_path / "up", ImportLimits(max_file_bytes=10, max_total_bytes=15), clock=clock)
    s = st.create()
    assert put(st, s, "a.xml", b"0123456789")[1] is None
    rel, issue = put(st, s, "b.xml", b"0123456789")
    assert issue is not None and issue.code == "upload_too_large" and listing(s.root) == ["a.xml"] and s.total_bytes == 10
    w, issue = st.open_file(s, "c.xml", 6)  # declared size would pass the total
    assert w is None and issue is not None and issue.code == "upload_too_large"


def test_total_size_limit_is_enforced_while_streaming_without_a_declared_size(tmp_path: Path, clock: Clock) -> None:
    st = UploadStore(tmp_path / "up", ImportLimits(max_file_bytes=10, max_total_bytes=15), clock=clock)
    s = st.create()
    assert put(st, s, "a.xml", b"0123456789")[1] is None
    w, issue = st.open_file(s, "b.xml", None)
    assert w is not None and issue is None
    assert w.write(b"01234") is None, "5 more bytes still fit in the total of 15"
    bad = w.write(b"5")
    assert bad is not None and bad.code == "upload_too_large"
    assert listing(s.root) == ["a.xml"] and s.total_bytes == 10 and s.rejected[-1]["code"] == "upload_too_large"


def test_file_count_limit(tmp_path: Path, clock: Clock) -> None:
    st = UploadStore(tmp_path / "up", ImportLimits(max_files=2), clock=clock)
    s = st.create()
    assert put(st, s, "a.xml")[1] is None and put(st, s, "b.xml")[1] is None
    assert put(st, s, "c.xml")[1].code == "too_many_files"  # type: ignore[union-attr]
    assert listing(s.root) == ["a.xml", "b.xml"]


def test_limits_are_the_import_limits_by_default(store: UploadStore) -> None:
    from navtrace.importer.limits import DEFAULT_LIMITS
    assert store.limits is DEFAULT_LIMITS and store.limits.max_total_bytes == 200 * 1024 * 1024


def test_rejected_files_are_recorded_with_readable_reasons(store: UploadStore) -> None:
    s = store.create()
    put(store, s, "../x.xml")
    put(store, s, "run.sh")
    assert [r["code"] for r in s.rejected] == ["path_traversal", "type_not_read"]
    assert all(r["reason"] and r["path"] for r in s.rejected)


# ------------------------------------------------------------------ links and special files already in the folder
def test_a_planted_symlink_at_the_destination_is_never_followed(store: UploadStore, tmp_path: Path) -> None:
    s = store.create()
    outside = tmp_path / "outside.xml"
    outside.write_text("precious")
    (s.root / "a.xml").symlink_to(outside)
    rel, issue = put(store, s, "a.xml", b"overwritten")
    assert issue is not None and issue.code == "path_unwritable"
    assert outside.read_text() == "precious"


def test_a_planted_dangling_symlink_is_not_created_through(store: UploadStore, tmp_path: Path) -> None:
    s = store.create()
    target = tmp_path / "new_outside.xml"
    (s.root / "a.xml").symlink_to(target)
    assert put(store, s, "a.xml")[1] is not None and not target.exists()


def test_a_planted_non_regular_file_is_not_written(store: UploadStore) -> None:
    s = store.create()
    (s.root / "a.xml").symlink_to("/dev/null")
    assert put(store, s, "a.xml")[1] is not None
    (s.root / "dir.xml").mkdir()
    assert put(store, s, "dir.xml")[1] is not None


def test_a_planted_folder_symlink_stops_the_write_and_creates_nothing_outside(store: UploadStore, tmp_path: Path) -> None:
    s = store.create()
    outside = tmp_path / "outside_dir"
    outside.mkdir()
    (s.root / "sub").symlink_to(outside)
    for path in ("sub/x.xml", "sub/new/deeper/x.xml"):
        rel, issue = put(store, s, path)
        assert issue is not None and issue.code == "path_blocked"
    assert os.listdir(outside) == []


def test_verify_tree_rejects_links_and_special_files(store: UploadStore, tmp_path: Path) -> None:
    s = store.create()
    put(store, s, "ok/a.xml")
    assert store.verify_tree(s) == []
    (s.root / "ok" / "link.xml").symlink_to(tmp_path)
    (s.root / "pipe.xml").touch()
    os.mkfifo(s.root / "fifo.stl")
    codes = sorted(i.code for i in store.verify_tree(s))
    assert codes == ["upload_not_regular", "upload_symlink"]
    assert {i.path for i in store.verify_tree(s)} == {"ok/link.xml", "fifo.stl"}


# ------------------------------------------------------------------ main file
def test_main_file_must_be_an_uploaded_model_file(store: UploadStore) -> None:
    s = store.create()
    put(store, s, "robot.urdf")
    put(store, s, "meshes/a.stl")
    ok, issue = store.resolve_main(s, "robot.urdf")
    assert issue is None and ok == s.root / "robot.urdf"
    for bad, code in (("meshes/a.stl", "main_not_uploaded"), ("nope.xml", "main_not_uploaded"), ("../x.xml", "path_traversal"), (None, "path_empty")):
        assert store.resolve_main(s, bad)[1].code == code  # type: ignore[union-attr]


def test_main_file_that_became_a_symlink_is_refused(store: UploadStore, tmp_path: Path) -> None:
    s = store.create()
    put(store, s, "robot.xml")
    (s.root / "robot.xml").unlink()
    outside = tmp_path / "o.xml"
    outside.write_text("<mujoco/>")
    (s.root / "robot.xml").symlink_to(outside)
    assert store.resolve_main(s, "robot.xml")[1].code == "main_outside"  # type: ignore[union-attr]


# ------------------------------------------------------------------ expiry and cleanup
def test_an_upload_expires_after_the_ttl_and_its_folder_is_removed(store: UploadStore, clock: Clock) -> None:
    s = store.create()
    put(store, s, "a.xml")
    clock.now += 3600
    assert store.get(s.upload_id) is s, "exactly at the limit it is still valid"
    clock.now += 1
    assert store.get(s.upload_id) is None and not s.root.exists()


def test_expiry_is_configurable_and_validated(tmp_path: Path, clock: Clock) -> None:
    st = UploadStore(tmp_path / "up", ttl_s=10, clock=clock)
    s = st.create()
    clock.now += 11
    assert st.get(s.upload_id) is None
    for bad in (0, -1, True, "3600"):
        with pytest.raises(ValueError):
            UploadStore(tmp_path / "up", ttl_s=bad, clock=clock)  # type: ignore[arg-type]


def test_cleanup_removes_expired_sessions_and_orphan_folders_but_not_live_ones(store: UploadStore, clock: Clock) -> None:
    live = store.create()
    old = store.create()
    clock.now += 4000
    live2 = store.create()  # create() runs the cleanup
    assert not old.root.exists() and not live.root.exists(), "both earlier sessions are past one hour"
    orphan = store.uploads_dir / ("f" * 32)
    orphan.mkdir()
    (orphan / "x.xml").write_text("x")
    stray = store.uploads_dir / "stray.txt"
    stray.write_text("x")
    assert store.cleanup() == 2
    assert live2.root.exists() and not orphan.exists() and not stray.exists()


def test_discard_removes_the_folder_and_only_that_folder(store: UploadStore) -> None:
    a, b = store.create(), store.create()
    put(store, a, "a.xml")
    assert store.discard(a.upload_id) is True and not a.root.exists() and b.root.exists()
    assert store.get(a.upload_id) is None and store.discard(a.upload_id) is False
    for bad in ("../x", "", "0" * 31, None):
        assert store.discard(bad) is False
    assert b.root.exists() and store.uploads_dir.exists()


def test_discard_does_not_follow_a_symlink_out_of_the_uploads_folder(store: UploadStore, tmp_path: Path) -> None:
    precious = tmp_path / "precious"
    precious.mkdir()
    (precious / "keep.txt").write_text("x")
    s = store.create()
    (s.root / "link").symlink_to(precious)
    store.discard(s.upload_id)
    assert (precious / "keep.txt").read_text() == "x" and not s.root.exists()
