import hashlib

from navtrace.core.hashing import sha256_bytes, sha256_file

EMPTY = "sha256:e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
ABC = "sha256:ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"


def test_known_vectors():
    assert sha256_bytes(b"") == EMPTY
    assert sha256_bytes(b"abc") == ABC


def test_prefix_and_hashlib_match():
    data = bytes(range(256)) * 10
    assert sha256_bytes(data) == "sha256:" + hashlib.sha256(data).hexdigest()


def test_file_hash(tmp_path):
    data = b"x" * (3 * 1024 * 1024 + 17)
    p = tmp_path / "f.bin"
    p.write_bytes(data)
    assert sha256_file(p) == sha256_bytes(data)
    assert sha256_file(str(p)).startswith("sha256:")


def test_empty_file(tmp_path):
    p = tmp_path / "e"
    p.write_bytes(b"")
    assert sha256_file(p) == EMPTY
