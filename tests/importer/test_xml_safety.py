"""XML safety and include discovery tests (basic validation; tmp_path only)."""

from __future__ import annotations

import pytest

from navtrace.importer.xml_safety import discover, safe_parse

OK = "<mujoco model='m'><worldbody><geom type='sphere' size='0.1'/></worldbody></mujoco>"

LAUGHS = (
    '<?xml version="1.0"?><!DOCTYPE lolz [<!ENTITY lol "lol">'
    '<!ENTITY lol2 "&lol;&lol;&lol;&lol;&lol;&lol;&lol;&lol;&lol;&lol;">'
    '<!ENTITY lol3 "&lol2;&lol2;&lol2;&lol2;&lol2;&lol2;&lol2;&lol2;&lol2;&lol2;">]><mujoco>&lol3;</mujoco>'
)

PAYLOADS = {
    "doctype": "<!DOCTYPE mujoco><mujoco/>",
    "internal_entity": '<!DOCTYPE mujoco [<!ENTITY x "y">]><mujoco a="&x;"/>',
    "external_entity": '<!DOCTYPE mujoco [<!ENTITY x SYSTEM "file:///etc/passwd">]><mujoco>&x;</mujoco>',
    "billion_laughs": LAUGHS,
    "parameter_entity": '<!DOCTYPE mujoco [<!ENTITY % p SYSTEM "http://example.invalid/x.dtd"> %p;]><mujoco/>',
}


def test_normal_model_parses():
    root, issue = safe_parse(OK.encode(), "m.xml")
    assert issue is None and root is not None and root.get("model") == "m"


@pytest.mark.parametrize("name", sorted(PAYLOADS))
def test_payload_rejected_with_reason(name):
    root, issue = safe_parse(PAYLOADS[name].encode(), "s.xml")
    assert root is None and issue is not None
    assert issue.code in {"dtd_forbidden", "entity_forbidden", "external_reference_forbidden"}
    assert "s.xml" in issue.reason and issue.field == "xml" and issue.path == "s.xml"


def test_malformed_xml_reports_parse_error():
    root, issue = safe_parse(b"<mujoco>", "s.xml")
    assert root is None and issue.code == "xml_parse_error"


def test_payload_in_main_file_stops_discovery(tmp_path):
    (tmp_path / "s.xml").write_text(PAYLOADS["external_entity"])
    result = discover(tmp_path / "s.xml", tmp_path)
    assert not result.ok and result.issues[0].code == "dtd_forbidden" and result.files == ()


def test_payload_in_include_rejected(tmp_path):
    (tmp_path / "s.xml").write_text("<mujoco><include file='a.xml'/></mujoco>")
    (tmp_path / "a.xml").write_text(PAYLOADS["billion_laughs"])
    result = discover(tmp_path / "s.xml", tmp_path)
    assert [i.code for i in result.issues] == ["dtd_forbidden"] and result.issues[0].path == "a.xml"


@pytest.mark.parametrize(
    "body",
    [
        "<extension><plugin plugin='mujoco.pid'/></extension>",
        "<worldbody><body><plugin plugin='x'/></body></worldbody>",
        "<worldbody><geom size='1' plugin='x'/></worldbody>",
    ],
)
def test_plugin_in_main_rejected(tmp_path, body):
    (tmp_path / "s.xml").write_text(f"<mujoco>{body}</mujoco>")
    result = discover(tmp_path / "s.xml", tmp_path)
    assert result.issues and {i.code for i in result.issues} == {"plugin_not_supported"}
    assert "plugin" in result.issues[0].reason


def test_plugin_in_include_rejected(tmp_path):
    (tmp_path / "s.xml").write_text("<mujoco><include file='a.xml'/></mujoco>")
    (tmp_path / "a.xml").write_text("<mujoco><extension><plugin plugin='p'/></extension></mujoco>")
    result = discover(tmp_path / "s.xml", tmp_path)
    assert {i.code for i in result.issues} == {"plugin_not_supported"}
    assert {i.path for i in result.issues} == {"a.xml"}


def _chain(tmp_path, n):
    """s.xml includes f1.xml, which includes f2.xml, ... up to fn.xml (depth n)."""
    names = ["s.xml"] + [f"f{i}.xml" for i in range(1, n + 1)]
    for cur, nxt in zip(names, names[1:]):
        (tmp_path / cur).write_text(f"<mujoco><include file='{nxt}'/></mujoco>")
    (tmp_path / names[-1]).write_text("<mujoco/>")


def test_include_depth_within_limit(tmp_path):
    _chain(tmp_path, 5)
    result = discover(tmp_path / "s.xml", tmp_path)
    assert result.ok and [f.depth for f in result.files] == [0, 1, 2, 3, 4, 5]


def test_include_depth_over_limit(tmp_path):
    _chain(tmp_path, 6)
    result = discover(tmp_path / "s.xml", tmp_path)
    assert [i.code for i in result.issues] == ["include_too_deep"]


def test_include_depth_limit_is_a_parameter(tmp_path):
    _chain(tmp_path, 2)
    assert discover(tmp_path / "s.xml", tmp_path, max_include_depth=1).issues[0].code == "include_too_deep"


def test_include_cycle(tmp_path):
    (tmp_path / "s.xml").write_text("<mujoco><include file='a.xml'/></mujoco>")
    (tmp_path / "a.xml").write_text("<mujoco><include file='b.xml'/></mujoco>")
    (tmp_path / "b.xml").write_text("<mujoco><include file='a.xml'/></mujoco>")
    result = discover(tmp_path / "s.xml", tmp_path)
    assert [i.code for i in result.issues] == ["include_cycle"]


def test_self_include_is_a_cycle(tmp_path):
    (tmp_path / "s.xml").write_text("<mujoco><include file='s.xml'/></mujoco>")
    assert [i.code for i in discover(tmp_path / "s.xml", tmp_path).issues] == ["include_cycle"]


def test_discovery_lists_includes_and_assets(tmp_path):
    (tmp_path / "meshes").mkdir()
    (tmp_path / "tex").mkdir()
    for p in ("meshes/a.stl", "tex/t.png", "meshes/h.png"):
        (tmp_path / p).write_bytes(b"x")
    (tmp_path / "s.xml").write_text(
        "<mujoco><compiler meshdir='meshes' texturedir='tex'/><include file='inc.xml'/>"
        "<asset><mesh name='a' file='a.stl'/><texture name='t' type='2d' file='t.png'/>"
        "<hfield name='h' file='h.png' size='1 1 1 1'/></asset></mujoco>"
    )
    (tmp_path / "inc.xml").write_text("<mujoco/>")
    result = discover(tmp_path / "s.xml", tmp_path)
    assert result.ok
    assert [(f.path, f.depth) for f in result.files] == [("s.xml", 0), ("inc.xml", 1)]
    assert {(a.path, a.kind) for a in result.assets} == {
        ("meshes/a.stl", "mesh"),
        ("tex/t.png", "texture"),
        ("meshes/h.png", "hfield"),
    }


def test_asset_escape_and_missing_reported(tmp_path):
    (tmp_path / "s.xml").write_text(
        "<mujoco><asset><mesh file='../x.stl'/><mesh file='gone.stl'/><mesh file='/etc/passwd'/></asset></mujoco>"
    )
    codes = [i.code for i in discover(tmp_path / "s.xml", tmp_path).issues]
    assert codes == ["path_escapes", "file_missing", "path_absolute"]


def test_urdf_mesh_discovery_and_package_rejected(tmp_path):
    (tmp_path / "a.stl").write_bytes(b"x")
    (tmp_path / "r.urdf").write_text(
        "<robot name='r'><link name='l'><visual><geometry>"
        "<mesh filename='a.stl'/></geometry></visual><collision><geometry>"
        "<mesh filename='package://pkg/b.stl'/></geometry></collision></link></robot>"
    )
    result = discover(tmp_path / "r.urdf", tmp_path)
    assert [(a.path, a.kind) for a in result.assets] == [("a.stl", "mesh")]
    assert [i.code for i in result.issues] == ["uri_rejected"]


def test_urdf_mujoco_compiler_meshdir_is_applied(tmp_path):
    (tmp_path / "meshes").mkdir()
    (tmp_path / "meshes" / "a.stl").write_bytes(b"x")
    body = "<link name='l'><visual><geometry><mesh filename='a.stl'/></geometry></visual></link>"
    (tmp_path / "r.urdf").write_text(
        f"<robot name='r'><mujoco><compiler meshdir='meshes'/></mujoco>{body}</robot>")
    result = discover(tmp_path / "r.urdf", tmp_path)
    assert result.ok and [(a.path, a.kind) for a in result.assets] == [("meshes/a.stl", "mesh")]
    # without the extension the file is looked up beside the URDF and reported missing
    (tmp_path / "n.urdf").write_text(f"<robot name='n'>{body}</robot>")
    assert [i.code for i in discover(tmp_path / "n.urdf", tmp_path).issues] == ["file_missing"]


def test_urdf_meshdir_cannot_leave_the_project(tmp_path):
    (tmp_path / "proj").mkdir()
    (tmp_path / "a.stl").write_bytes(b"x")
    (tmp_path / "proj" / "r.urdf").write_text(
        "<robot name='r'><mujoco><compiler meshdir='..'/></mujoco><link name='l'><visual><geometry>"
        "<mesh filename='a.stl'/></geometry></visual></link></robot>")
    result = discover(tmp_path / "proj" / "r.urdf", tmp_path / "proj")
    assert [i.code for i in result.issues] == ["path_escapes"]


# Review fixes (basic validation; results are data).


@pytest.mark.parametrize("encoding", ["foo", "x-unknown-9", ""])
def test_unknown_encoding_is_an_issue_not_an_exception(encoding):
    data = f'<?xml version="1.0" encoding="{encoding}"?><mujoco/>'.encode()
    root, issue = safe_parse(data, "e.xml")
    assert root is None and issue is not None and issue.code == "xml_parse_error"


def test_discover_unknown_encoding_is_an_issue(tmp_path):
    (tmp_path / "a.xml").write_bytes(b'<?xml version="1.0" encoding="foo"?><mujoco/>')
    result = discover(tmp_path / "a.xml", tmp_path)
    assert not result.ok and result.issues[0].code == "xml_parse_error"


def test_main_file_outside_project_is_rejected(tmp_path):
    project = tmp_path / "project"
    project.mkdir()
    outside = tmp_path / "outside.xml"
    outside.write_text(OK)
    result = discover(outside, project)
    assert not result.ok and not result.files
    assert result.issues[0].code == "path_escapes" and result.issues[0].field == "main_file"


def test_main_file_symlink_to_outside_is_rejected(tmp_path):
    project = tmp_path / "project"
    project.mkdir()
    outside = tmp_path / "outside.xml"
    outside.write_text(OK)
    (project / "link.xml").symlink_to(outside)
    result = discover(project / "link.xml", project)
    assert not result.ok and result.issues[0].code == "symlink_escapes"


def test_main_file_in_subfolder_is_accepted(tmp_path):
    (tmp_path / "sub").mkdir()
    (tmp_path / "sub" / "a.xml").write_text(OK)
    assert discover(tmp_path / "sub" / "a.xml", tmp_path).ok


def test_non_int_limits_are_issues_not_exceptions(tmp_path):
    from navtrace.importer.limits import ImportLimits

    (tmp_path / "a.xml").write_text(OK)
    result = discover(tmp_path / "a.xml", tmp_path, limits=ImportLimits(max_include_depth="3"))  # type: ignore[arg-type]
    assert not result.ok and result.issues[0].code == "limit_invalid"
    result = discover(tmp_path / "a.xml", tmp_path, max_include_depth=0)
    assert not result.ok and result.issues[0].code == "limit_invalid"


def test_file_over_size_limit_is_not_read(tmp_path):
    from navtrace.importer.limits import ImportLimits

    (tmp_path / "a.xml").write_text(OK)
    result = discover(tmp_path / "a.xml", tmp_path, limits=ImportLimits(max_file_bytes=10))
    assert not result.ok and result.issues[0].code == "file_too_large" and not result.files


# M9c: plugin detection by element name alone.


@pytest.mark.parametrize(
    "body",
    ["<plugin/>", "<extension><plugin plugin_id='x'/></extension>".replace(" plugin_id='x'", ""), "<Plugin/>"],
)
def test_plugin_element_name_only_is_rejected(tmp_path, body):
    (tmp_path / "a.xml").write_text(f"<mujoco>{body}</mujoco>")
    result = discover(tmp_path / "a.xml", tmp_path)
    assert not result.ok
    assert {i.code for i in result.issues} == {"plugin_not_supported"}
    assert any("<" in (i.detail or "") for i in result.issues)


@pytest.mark.parametrize("encoding", ["utf-7", "idna"])
def test_safe_parse_decoder_valueerror_is_an_issue(encoding):
    """These declared encodings raise ValueError (not ParseError or LookupError) in the decoder."""
    data = f'<?xml version="1.0" encoding="{encoding}"?><mujoco/>'.encode()
    root, issue = safe_parse(data, "m.xml")
    assert root is None and issue is not None and issue.code == "xml_parse_error"


def test_discover_reports_invalid_file_size_limit_without_reading(tmp_path):
    from navtrace.importer.limits import ImportLimits

    (tmp_path / "a.xml").write_text(OK)
    result = discover(tmp_path / "a.xml", tmp_path, limits=ImportLimits(max_file_bytes=0))
    assert [i.code for i in result.issues] == ["limit_invalid"]
    assert result.issues[0].field == "max_file_bytes" and result.files == ()


def test_file_of_exactly_max_file_bytes_is_accepted(tmp_path):
    from navtrace.importer.limits import ImportLimits

    data = OK.encode()
    (tmp_path / "a.xml").write_bytes(data)
    assert discover(tmp_path / "a.xml", tmp_path, limits=ImportLimits(max_file_bytes=len(data))).ok
    over = discover(tmp_path / "a.xml", tmp_path, limits=ImportLimits(max_file_bytes=len(data) - 1))
    assert [i.code for i in over.issues] == ["file_too_large"]
