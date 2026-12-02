import mujoco
import pytest

from navtrace.core.hashing import sha256_bytes
from navtrace.sim.model_loader import load_model_from_path, load_model_from_string
from navtrace.sim.model_refs import collect_references

MINIMAL = '<mujoco model="m"><worldbody><geom type="sphere" size="0.1"/></worldbody></mujoco>'


def test_load_from_string_identity():
    result = load_model_from_string(MINIMAL)
    assert result.ok and result.model is not None and result.identity is not None
    assert result.identity.model_name == "m"
    assert result.identity.model_hash == sha256_bytes(MINIMAL.encode())
    assert result.identity.mujoco_version == mujoco.__version__
    assert dict(result.identity.asset_hashes) == {}


def test_load_from_path_with_include_hashes_asset(tmp_path):
    inc = b'<mujoco><worldbody><geom name="g" type="sphere" size="0.1"/></worldbody></mujoco>'
    main = b'<mujoco model="scene"><include file="part.xml"/></mujoco>'
    (tmp_path / "part.xml").write_bytes(inc)
    (tmp_path / "scene.xml").write_bytes(main)
    result = load_model_from_path(tmp_path / "scene.xml")
    assert result.ok
    assert result.identity.model_hash == sha256_bytes(main)
    assert dict(result.identity.asset_hashes) == {"part.xml": sha256_bytes(inc)}
    assert result.model.ngeom == 1


def test_string_assets_are_hashed():
    xml = '<mujoco><asset><mesh name="a" file="a.obj"/></asset><worldbody><geom type="mesh" mesh="a"/></worldbody></mujoco>'
    obj = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\nf 1 2 4\nf 1 3 4\nf 2 3 4\n"
    result = load_model_from_string(xml, {"a.obj": obj})
    assert result.ok
    assert dict(result.identity.asset_hashes) == {"a.obj": sha256_bytes(obj)}


def test_compile_error_is_data_with_detail():
    result = load_model_from_string("<mujoco><worldbody><geom type='nope'/></worldbody></mujoco>")
    assert not result.ok and result.model is None and result.identity is None
    assert result.issues[0].code == "compile_failed"
    assert result.issues[0].detail


def test_malformed_xml_is_reported(tmp_path):
    (tmp_path / "bad.xml").write_text("<mujoco><worldbody>")
    result = load_model_from_path(tmp_path / "bad.xml")
    assert not result.ok and result.issues[0].code == "xml_parse_error"


def test_missing_model_file(tmp_path):
    result = load_model_from_path(tmp_path / "none.xml")
    assert not result.ok and result.issues[0].code == "file_unreadable"


def test_missing_include_reported_before_compile(tmp_path):
    (tmp_path / "s.xml").write_text('<mujoco><include file="gone.xml"/></mujoco>')
    result = load_model_from_path(tmp_path / "s.xml")
    assert not result.ok and result.issues[0].code == "file_missing"


@pytest.mark.parametrize("ref", ["../outside.xml", "/etc/hostname", "file:///etc/hostname", "http://example.invalid/a.xml"])
def test_unsafe_reference_rejected_and_not_read(tmp_path, ref):
    (tmp_path.parent / "outside.xml").write_text("<mujoco/>")
    (tmp_path / "s.xml").write_text(f'<mujoco><include file="{ref}"/></mujoco>')
    refs = collect_references(tmp_path / "s.xml")
    assert [i.code for i in refs.issues] == ["path_not_allowed"]
    assert dict(refs.asset_hashes) == {}
    assert not load_model_from_path(tmp_path / "s.xml").ok


def test_dtd_rejected(tmp_path):
    (tmp_path / "s.xml").write_text('<!DOCTYPE mujoco [<!ENTITY x "y">]><mujoco/>')
    result = load_model_from_path(tmp_path / "s.xml")
    assert not result.ok and result.issues[0].code == "dtd_not_supported"


def test_meshdir_applied(tmp_path):
    (tmp_path / "meshes").mkdir()
    obj = b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\nf 1 2 4\nf 1 3 4\nf 2 3 4\n"
    (tmp_path / "meshes" / "a.obj").write_bytes(obj)
    (tmp_path / "s.xml").write_text(
        '<mujoco><compiler meshdir="meshes"/><asset><mesh name="a" file="a.obj"/></asset>'
        '<worldbody><geom type="mesh" mesh="a"/></worldbody></mujoco>'
    )
    result = load_model_from_path(tmp_path / "s.xml")
    assert result.ok
    assert dict(result.identity.asset_hashes) == {"meshes/a.obj": sha256_bytes(obj)}
