"""Batch 1B task 3.2: raw MuJoCo STL and OBJ behaviour (pinned mujoco 3.17.0).

Each test records one exact case with an explicit pass/fail expectation. These tests show what
MuJoCo itself does for tiny generated fixtures. They do NOT show general mesh compatibility.
Tests that show MuJoCo following an unsafe path document raw behaviour only: the NAVTRACE
importer must reject such paths BEFORE compile and this spike does not weaken that rule.
"""
from __future__ import annotations

import math
import os
import struct
from pathlib import Path

import pytest

from spikes.batch1b.mesh_loading import (
    CUBE_VERTS, CUBE_QUADS, cube_obj, cube_tri_obj, cube_tris, concave_bowl_tris, drop_test,
    indexed_obj_bytes, load_single_mesh, mjcf_for_meshes, obj_bytes, quads_to_tris, stl_ascii_bytes,
    stl_binary_bytes, tetra_tris, try_compile, try_compile_string, uv_sphere, write_project,
)

CUBE_STL = stl_binary_bytes(cube_tris())
ZERO_TRI = ((0.0, 0.0, 0.0),) * 3
COLLINEAR_TRI = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 0.0))
BALL = '<body name="ball" pos="0 0 {z}"><freejoint/><geom type="sphere" size=".1" mass="1"/></body>'


def cube_tri_faces() -> list[list[int]]:
    return [[i + 1 for i in t] for t in quads_to_tris(CUBE_QUADS)]


def expect_fail(outcome, *fragments: str) -> None:
    assert not outcome.ok, "expected MuJoCo to reject this file"
    for f in fragments:
        assert f in outcome.error, f"{f!r} not in {outcome.error!r}"


# ------------------------------------------------------------ (a) STL


def test_binary_stl_loads(tmp_path):
    o = load_single_mesh(tmp_path, "cube.stl", CUBE_STL)
    assert o.ok and (o.nmeshvert, o.nmeshface) == (8, 12)


def test_binary_stl_with_solid_header_still_loads(tmp_path):
    # A binary STL whose 80-byte header starts with "solid" is not mistaken for ASCII.
    data = stl_binary_bytes(cube_tris(), header=b"solid looks ascii")
    assert load_single_mesh(tmp_path, "cube.stl", data).ok


def test_ascii_stl_is_rejected(tmp_path):
    # Recorded result: MuJoCo 3.17.0 has no ASCII STL reader. The error text hints at ASCII.
    o = load_single_mesh(tmp_path, "cube.stl", stl_ascii_bytes(cube_tris()))
    expect_fail(o, "stl_decoder: number of faces should be between 1 and 200000", "perhaps this is an ASCII file?")


@pytest.mark.parametrize("meshdir,rel,attr", [
    (None, "cube.stl", "cube.stl"),
    (None, "a/b/cube.stl", "a/b/cube.stl"),
    ("meshes", "meshes/cube.stl", "cube.stl"),
    ("meshes/", "meshes/cube.stl", "cube.stl"),
    ("./meshes", "meshes/cube.stl", "cube.stl"),
    ("meshes", "meshes/sub/cube.stl", "sub/cube.stl"),
])
def test_relative_paths_and_meshdir_variations_load(tmp_path, meshdir, rel, attr):
    o = load_single_mesh(tmp_path, rel, CUBE_STL, meshdir=meshdir, file_attr=attr)
    assert o.ok and o.nmeshface == 12


def test_meshdir_set_but_file_outside_meshdir_is_not_found(tmp_path):
    # file is at project/cube.stl but meshdir="meshes": MuJoCo looks only at meshes/cube.stl.
    o = load_single_mesh(tmp_path, "cube.stl", CUBE_STL, meshdir="meshes", file_attr="cube.stl")
    expect_fail(o, "Error opening file 'meshes/cube.stl'")


def test_missing_mesh_file(tmp_path):
    xml_path = write_project(tmp_path, {}, mjcf_for_meshes([("m", "nothere.stl")]))
    expect_fail(try_compile(xml_path), "Error opening file 'nothere.stl'")


def test_xml_in_subdirectory_resolves_mesh_next_to_xml(tmp_path):
    (tmp_path / "models").mkdir()
    (tmp_path / "models/c.stl").write_bytes(CUBE_STL)
    (tmp_path / "models/m.xml").write_text(mjcf_for_meshes([("m", "c.stl")]))
    assert try_compile(tmp_path / "models/m.xml").ok


def test_unicode_and_space_in_file_name(tmp_path):
    assert load_single_mesh(tmp_path, "my mesh \u00e9.stl", CUBE_STL).ok


def test_two_meshes_one_bad_names_the_bad_element(tmp_path):
    xml = mjcf_for_meshes([("good", "c.stl"), ("bad", "b.stl")])
    o = try_compile(write_project(tmp_path, {"c.stl": CUBE_STL, "b.stl": b""}, xml))
    expect_fail(o, "is empty", "Element name 'bad'")


# ------------------------------------------------------------ (c) OBJ


def test_obj_vertices_and_triangle_faces_only(tmp_path):
    o = load_single_mesh(tmp_path, "c.obj", cube_tri_obj())
    assert o.ok and (o.nmeshvert, o.nmeshface) == (8, 12)


def test_obj_with_normals_and_texcoords(tmp_path):
    faces = [[f"{i}/1/1" for i in f] for f in cube_tri_faces()]
    data = obj_bytes(CUBE_VERTS, faces, extra="vt 0 0\nvn 0 0 1")
    o = load_single_mesh(tmp_path, "c.obj", data)
    assert o.ok and (o.nmeshvert, o.nmeshface) == (8, 12)


def test_obj_quads_are_triangulated(tmp_path):
    o = load_single_mesh(tmp_path, "c.obj", cube_obj())  # 6 quads
    assert o.ok and o.nmeshface == 12


def test_obj_ngon_is_triangulated(tmp_path):
    ring = [(math.cos(2 * math.pi * i / 6), math.sin(2 * math.pi * i / 6), 0.0) for i in range(6)]
    verts = ring + [(0.0, 0.0, 1.0)]
    faces = [[1, 2, 3, 4, 5, 6]] + [[i, i % 6 + 1, 7] for i in range(1, 7)]
    o = load_single_mesh(tmp_path, "c.obj", obj_bytes(verts, faces))
    assert o.ok and o.nmeshvert == 7 and o.nmeshface == 10  # hexagon -> 4 tris, plus 6 side tris


def test_obj_multiple_objects_materials_and_missing_mtl_reference(tmp_path):
    data = b"mtllib missing.mtl\no first\nusemtl red\n" + cube_tri_obj() + b"o second\nusemtl blue\n"
    o = load_single_mesh(tmp_path, "c.obj", data)
    assert o.ok and o.nmeshface == 12  # the mtl file is never needed and never opened


def test_obj_with_crlf_line_endings(tmp_path):
    assert load_single_mesh(tmp_path, "c.obj", cube_tri_obj().replace(b"\n", b"\r\n")).ok


def test_obj_negative_relative_index_is_accepted(tmp_path):
    data = obj_bytes(CUBE_VERTS, [[-1, -2, -3]] + cube_tri_faces())
    o = load_single_mesh(tmp_path, "c.obj", data)
    assert o.ok and o.nmeshface == 13


def test_obj_non_numeric_vertex_line_is_silently_accepted(tmp_path):
    # Recorded surprise: "v a b c" does not raise. A preflight must not rely on MuJoCo to catch it.
    assert load_single_mesh(tmp_path, "c.obj", b"v a b c\n" + cube_tri_obj()).ok


# ------------------------------------------------------------ (d) collision, hull, (e) scale


def test_mesh_collision_geom_stops_a_dropped_sphere(tmp_path):
    xml = mjcf_for_meshes([("m", "c.stl")], body=BALL.format(z=1.5), ground=False)
    xml = xml.replace('pos="0 0 0"', 'pos="0 0 0.5"')  # cube top face at z = 1.0
    o = try_compile(write_project(tmp_path, {"c.stl": CUBE_STL}, xml))
    assert o.ok
    r = drop_test(o.model)
    assert r["contacted"] and r["ncon"] == 1
    assert r["z"] == pytest.approx(1.1, abs=5e-3)  # sphere radius .1 resting on the top face


def test_obj_mesh_collision_geom_also_works(tmp_path):
    xml = mjcf_for_meshes([("m", "c.obj")], body=BALL.format(z=1.5), ground=False)
    xml = xml.replace('pos="0 0 0"', 'pos="0 0 0.5"')
    o = try_compile(write_project(tmp_path, {"c.obj": cube_tri_obj()}, xml))
    assert o.ok and drop_test(o.model)["z"] == pytest.approx(1.1, abs=5e-3)


def test_non_convex_mesh_collides_as_its_convex_hull(tmp_path):
    # An open bowl (rim z=0.5, centre z=0). A sphere dropped on the centre rests on the hull
    # (the flat rim plane, z = 0.5 + 0.1), not inside the bowl, so the concavity is ignored.
    xml = mjcf_for_meshes([("m", "b.stl")], body=BALL.format(z=2), ground=False)
    o = try_compile(write_project(tmp_path, {"b.stl": stl_binary_bytes(concave_bowl_tris())}, xml))
    assert o.ok
    r = drop_test(o.model)
    assert r["contacted"]
    assert r["z"] == pytest.approx(0.6, abs=0.02)
    assert r["z"] > 0.3  # a true bowl floor would let the sphere sink to about z = 0.1


@pytest.mark.parametrize("scale,expected_max", [
    ("2 2 2", (1.0, 1.0, 1.0)),
    ("0.5 1 3", (0.25, 0.5, 1.5)),
    ("-1 1 1", (0.5, 0.5, 0.5)),
])
def test_scale_attribute_scales_vertices(tmp_path, scale, expected_max):
    xml = mjcf_for_meshes([("m", "c.stl")], mesh_attrs=f'scale="{scale}"')
    o = try_compile(write_project(tmp_path, {"c.stl": CUBE_STL}, xml))
    assert o.ok
    vmax = o.model.mesh_vert.reshape(-1, 3).max(axis=0)
    assert tuple(round(float(v), 6) for v in vmax) == expected_max


def test_zero_scale_is_rejected(tmp_path):
    xml = mjcf_for_meshes([("m", "c.stl")], mesh_attrs='scale="0 1 1"')
    expect_fail(try_compile(write_project(tmp_path, {"c.stl": CUBE_STL}, xml)), "mesh volume is too small")


def test_tiny_mesh_without_scale_is_rejected_for_volume(tmp_path):
    # A 1 micrometre cube: rejected because its volume is below MuJoCo's minimum.
    o = load_single_mesh(tmp_path, "c.stl", stl_binary_bytes(cube_tris(1e-6)))
    expect_fail(o, "mesh volume is too small")


# ------------------------------------------------------------ (f) invalid, corrupt, degenerate


def test_empty_stl(tmp_path):
    expect_fail(load_single_mesh(tmp_path, "c.stl", b""), "is empty")


def test_empty_obj(tmp_path):
    expect_fail(load_single_mesh(tmp_path, "c.obj", b""), "at least 4 vertices required")


def test_stl_zero_bytes_header_is_invalid(tmp_path):
    expect_fail(load_single_mesh(tmp_path, "c.stl", b"\x00" * 50), "invalid header")


def test_stl_truncated(tmp_path):
    expect_fail(load_single_mesh(tmp_path, "c.stl", CUBE_STL[:200]), "has wrong size")


def test_stl_trailing_bytes(tmp_path):
    expect_fail(load_single_mesh(tmp_path, "c.stl", CUBE_STL + b"xx"), "has wrong size")


def test_stl_face_count_field_lies(tmp_path):
    data = CUBE_STL[:80] + struct.pack("<I", 1_000_000) + CUBE_STL[84:]
    expect_fail(load_single_mesh(tmp_path, "c.stl", data), "number of faces should be between 1 and 200000")


def test_stl_random_bytes(tmp_path):
    import random
    data = bytes(random.Random(7).getrandbits(8) for _ in range(500))
    assert not load_single_mesh(tmp_path, "c.stl", data).ok  # exact text depends on the bytes


def test_stl_zero_faces(tmp_path):
    expect_fail(load_single_mesh(tmp_path, "c.stl", stl_binary_bytes([])), "number of faces should be between 1 and 200000")


def test_obj_face_index_out_of_range(tmp_path):
    data = obj_bytes(CUBE_VERTS, [[1, 2, 99]] + cube_tri_faces())
    expect_fail(load_single_mesh(tmp_path, "c.obj", data), "in face 0, vertex index 98 does not exist")


def test_obj_face_index_zero(tmp_path):
    data = obj_bytes(CUBE_VERTS, [[0, 1, 2]] + cube_tri_faces())
    expect_fail(load_single_mesh(tmp_path, "c.obj", data), "obj_decoder: could not parse OBJ file")


def test_obj_with_only_three_vertices(tmp_path):
    expect_fail(load_single_mesh(tmp_path, "c.obj", obj_bytes(CUBE_VERTS[:3], [[1, 2, 3]])),
                "at least 4 vertices required")


@pytest.mark.parametrize("n_tris", [1, 2])
def test_too_few_faces_stl(tmp_path, n_tris):
    o = load_single_mesh(tmp_path, "c.stl", stl_binary_bytes(cube_tris()[:n_tris]))
    expect_fail(o, "at least 4 vertices required") if n_tris == 1 else expect_fail(o, "coplanar vertices")


def test_tetrahedron_with_four_faces_loads_and_three_faces_also_loads(tmp_path):
    # 4 faces: a closed tetrahedron. 3 faces: an open tetrahedron, still 4 vertices, still loads.
    assert load_single_mesh(tmp_path / "a", "t.stl", stl_binary_bytes(tetra_tris())).nmeshface == 4
    o3 = load_single_mesh(tmp_path / "b", "t.stl", stl_binary_bytes(tetra_tris()[:3]))
    assert o3.ok and o3.nmeshface == 3


def test_flat_mesh_has_coplanar_vertices_even_with_shell_inertia(tmp_path):
    quad = [((0, 0, 0), (1, 0, 0), (1, 1, 0)), ((0, 0, 0), (1, 1, 0), (0, 1, 0))]
    o = load_single_mesh(tmp_path, "c.stl", stl_binary_bytes(quad), mesh_attrs='inertia="shell"')
    expect_fail(o, "coplanar vertices, cannot compute convex hull")


@pytest.mark.parametrize("tri", [ZERO_TRI, COLLINEAR_TRI], ids=["zero-area", "collinear"])
def test_only_degenerate_triangles(tmp_path, tri):
    expect_fail(load_single_mesh(tmp_path, "c.stl", stl_binary_bytes([tri] * 12)), "at least 4 vertices required")


def test_degenerate_triangles_among_valid_ones_are_kept_silently(tmp_path):
    # Recorded: 8 cube vertices + 3 degenerate-triangle vertices, 12 + 2 faces. No warning, no error.
    data = stl_binary_bytes(cube_tris() + [ZERO_TRI, COLLINEAR_TRI])
    o = load_single_mesh(tmp_path, "c.stl", data)
    assert o.ok and (o.nmeshvert, o.nmeshface) == (11, 14)


def test_nan_vertex_stl(tmp_path):
    bad = ((float("nan"), 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    expect_fail(load_single_mesh(tmp_path, "c.stl", stl_binary_bytes(cube_tris() + [bad])), "is not finite")


def test_inf_vertex_stl(tmp_path):
    bad = ((float("inf"), 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    expect_fail(load_single_mesh(tmp_path, "c.stl", stl_binary_bytes(cube_tris() + [bad])), "exceeds maximum bounds")


# ------------------------------------------------------------ (g) unsupported formats and extensions


@pytest.mark.parametrize("name,data", [
    ("c.dae", b"<COLLADA/>"), ("c.glb", b"glTF"), ("c.ply", b"ply\nformat ascii 1.0\nend_header\n"),
    ("c.txt", CUBE_STL), ("c", CUBE_STL), ("c.bin", CUBE_STL),
])
def test_unsupported_extensions_have_no_decoder(tmp_path, name, data):
    expect_fail(load_single_mesh(tmp_path, name, data), "no decoder found for mesh file")


def test_msh_extension_is_claimed_by_a_decoder_but_needs_msh_content(tmp_path):
    # MuJoCo has a decoder for .msh (its own binary format). Arbitrary content is rejected.
    expect_fail(load_single_mesh(tmp_path, "c.msh", b"x"), "missing header in MSH file")


def test_uppercase_extensions_load(tmp_path):
    assert load_single_mesh(tmp_path / "a", "c.STL", CUBE_STL).ok
    assert load_single_mesh(tmp_path / "b", "c.OBJ", cube_tri_obj()).ok


def test_content_type_attribute_does_not_rescue_unknown_extension(tmp_path):
    o = load_single_mesh(tmp_path, "c.bin", CUBE_STL, mesh_attrs='content_type="model/stl"')
    expect_fail(o, "no decoder found for mesh file")


def test_stl_content_with_obj_extension(tmp_path):
    expect_fail(load_single_mesh(tmp_path, "c.obj", CUBE_STL), "at least 4 vertices required")


def test_obj_content_with_stl_extension(tmp_path):
    expect_fail(load_single_mesh(tmp_path, "c.stl", cube_obj()), "number of faces should be between 1 and 200000")


def test_ascii_stl_content_with_obj_extension(tmp_path):
    expect_fail(load_single_mesh(tmp_path, "c.obj", stl_ascii_bytes(cube_tris())), "at least 4 vertices required")


# ------------------------------------------------------------ (h) raw path behaviour (documentation only)
# NAVTRACE's importer must reject every case in this section before compile. These tests record
# only what MuJoCo itself does, so the preflight can be designed.


@pytest.fixture
def world(tmp_path):
    outside = tmp_path / "outside"
    outside.mkdir()
    (outside / "o.stl").write_bytes(CUBE_STL)
    return tmp_path, tmp_path / "proj", outside


@pytest.mark.parametrize("attr", [
    "package://robot/c.stl", "file:///etc/x.stl", "http://example.invalid/x.stl",
])
def test_uri_style_paths_are_not_resolved_by_mujoco(world, attr):
    _, proj, _ = world
    o = load_single_mesh(proj, "c.stl", CUBE_STL, file_attr=attr)
    expect_fail(o, "Error opening file")
    # MuJoCo collapses '//' after the scheme, so the error shows e.g. 'package:/robot/c.stl'.


def test_package_path_is_not_resolved_even_if_a_matching_directory_exists(world):
    _, proj, _ = world
    o = load_single_mesh(proj, "package:/robot/c.stl", CUBE_STL, file_attr="package://robot/c.stl")
    expect_fail(o, "Error opening file 'package:/robot/c.stl'")


def test_raw_mujoco_follows_absolute_path_outside_project(world):
    _, proj, outside = world
    assert load_single_mesh(proj, "x.stl", CUBE_STL, file_attr=str(outside / "o.stl")).ok


def test_raw_mujoco_follows_parent_directory_path(world):
    _, proj, _ = world
    assert load_single_mesh(proj, "x.stl", CUBE_STL, file_attr="../outside/o.stl").ok


def test_raw_mujoco_follows_parent_directory_meshdir(world):
    _, proj, _ = world
    assert load_single_mesh(proj, "x.stl", CUBE_STL, meshdir="../outside", file_attr="o.stl").ok


def test_raw_mujoco_follows_symlinked_file_escaping_project(world):
    _, proj, outside = world
    proj.mkdir()
    os.symlink(outside / "o.stl", proj / "link.stl")
    assert try_compile(write_project(proj, {}, mjcf_for_meshes([("m", "link.stl")]))).ok


def test_raw_mujoco_follows_symlinked_directory_escaping_project(world):
    _, proj, outside = world
    proj.mkdir()
    os.symlink(outside, proj / "linkdir")
    assert try_compile(write_project(proj, {}, mjcf_for_meshes([("m", "linkdir/o.stl")]))).ok


def test_raw_mujoco_follows_include_outside_project(world):
    _, proj, outside = world
    proj.mkdir()
    (outside / "inc.xml").write_text("<mujoco><worldbody/></mujoco>")
    (proj / "m.xml").write_text('<mujoco><include file="../outside/inc.xml"/></mujoco>')
    assert try_compile(proj / "m.xml").ok


def test_backslash_path_is_normalised_not_followed(world):
    _, proj, _ = world
    expect_fail(load_single_mesh(proj, "x.stl", CUBE_STL, file_attr="sub\\x.stl"), "Error opening file 'sub/x.stl'")


def test_file_attribute_naming_a_directory(world):
    _, proj, _ = world
    expect_fail(load_single_mesh(proj, "sub/x.stl", CUBE_STL, file_attr="sub"), "no decoder found for mesh file")


def test_from_xml_string_without_asset_dict_cannot_find_relative_mesh():
    expect_fail(try_compile_string(mjcf_for_meshes([("m", "c.stl")])), "Error opening file 'c.stl'")


def test_from_xml_string_with_asset_dict_loads_without_touching_disk():
    assert try_compile_string(mjcf_for_meshes([("m", "c.stl")]), {"c.stl": CUBE_STL}).ok


# ------------------------------------------------------------ limits and compile time


def _sphere_stl(n_lat, n_lon):
    v, f = uv_sphere(n_lat, n_lon)
    return v, f, stl_binary_bytes([(v[a], v[b], v[c]) for a, b, c in f])


def test_about_50k_faces_stl_and_obj_compile_time_recorded(tmp_path):
    v, f, stl = _sphere_stl(158, 159)
    assert 49000 <= len(f) <= 51000
    o_stl = load_single_mesh(tmp_path / "s", "s.stl", stl)
    o_obj = load_single_mesh(tmp_path / "o", "s.obj", indexed_obj_bytes(v, f))
    assert o_stl.ok and o_obj.ok and o_stl.nmeshface == o_obj.nmeshface == len(f)
    # Measured on the Reference_Machine: about 0.7 s each. Loose bound only; timing is not asserted tightly.
    assert o_stl.seconds < 30 and o_obj.seconds < 30
    print(f"50k faces: stl {o_stl.seconds:.3f}s obj {o_obj.seconds:.3f}s faces={len(f)} verts={o_stl.nmeshvert}")


def test_stl_face_count_limit_is_200000(tmp_path):
    cube = cube_tris()
    ok = load_single_mesh(tmp_path / "a", "s.stl", stl_binary_bytes((cube * 16667)[:200000]))
    assert ok.ok and ok.nmeshface == 200000
    over = load_single_mesh(tmp_path / "b", "s.stl", stl_binary_bytes((cube * 16667)[:200001]))
    expect_fail(over, "number of faces should be between 1 and 200000")


@pytest.mark.slow
def test_obj_has_no_200000_face_limit(tmp_path):
    # 179400 faces here; the OBJ reader's own limit was not found. Larger files were not tried.
    v, f = uv_sphere(300, 300)
    o = load_single_mesh(tmp_path, "s.obj", indexed_obj_bytes(v, f))
    assert o.ok and o.nmeshface == len(f)
