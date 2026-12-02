"""Batch 1B 3.1: URDF import investigation (pinned MuJoCo 3.17.0).

Each test pins one observed behaviour for the specific fixture or variant. It
is evidence for that case only, not a claim of general URDF support.
"""
from __future__ import annotations

import re
import shutil
import sys
from pathlib import Path

import mujoco
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from spikes.batch1b import urdf_import as ui  # noqa: E402

FIXTURES = ROOT / "tests" / "fixtures" / "models"
URDF = FIXTURES / "tiny_diffdrive.urdf"
STL = FIXTURES / "urdf_assets" / "chassis_visual.stl"
ROUTES = ("MjModel.from_xml_path", "MjSpec.from_file")


@pytest.fixture()
def proj(tmp_path: Path) -> Path:
    """A writable copy of the fixture project (URDF + urdf_assets)."""
    d = tmp_path / "proj"
    d.mkdir()
    shutil.copy(URDF, d / "robot.urdf")
    shutil.copytree(FIXTURES / "urdf_assets", d / "urdf_assets")
    return d


def variant(proj: Path, name: str, edit) -> Path:
    text = (proj / "robot.urdf").read_text()
    out = proj / name
    out.write_text(edit(text))
    return out


def models(path: Path) -> dict:
    return ui.try_compile(path)


def assert_fails_both(path: Path, pattern: str) -> None:
    res = models(path)
    for route in ROUTES:
        assert not res[route].ok, route
        assert re.search(pattern, res[route].error or "", re.S), res[route].error


def assert_ok_both(path: Path) -> dict:
    res = models(path)
    for route in ROUTES:
        assert res[route].ok, (route, res[route].error)
    return res


# ---- fixture and generator -------------------------------------------------

def test_version_is_pinned():
    assert mujoco.__version__ == "3.17.0"


def test_committed_stl_matches_stdlib_generator():
    assert STL.read_bytes() == ui.tiny_tetra_stl_bytes()


# ---- compile, zero actuators, listing -------------------------------------

def test_fixture_compiles_on_both_routes_with_zero_actuators():
    res = assert_ok_both(URDF)
    for route in ROUTES:
        d = ui.describe_model(res[route].model)
        assert d.n_actuators == 0
        assert d.n_meshes == 1


def test_default_listing_shows_only_wheel_bodies_and_two_hinge_joints():
    d = ui.describe_model(ui.try_compile(URDF)["MjModel.from_xml_path"].model)
    assert d.bodies == ["world", "left_wheel", "right_wheel"]
    assert [j.name for j in d.joints] == ["left_wheel_joint", "right_wheel_joint"]
    for j in d.joints:
        assert j.type == "hinge"
        assert j.axis == (0.0, 1.0, 0.0)


def test_continuous_joint_is_unlimited_hinge():
    d = ui.describe_model(ui.try_compile(URDF)["MjModel.from_xml_path"].model)
    assert all(not j.limited and j.range == (0.0, 0.0) for j in d.joints)


def test_both_routes_give_same_structure():
    res = models(URDF)
    a = ui.describe_model(res[ROUTES[0]].model)
    b = ui.describe_model(res[ROUTES[1]].model)
    assert a == b


# ---- root link, fixed joints, fusestatic -----------------------------------

def test_root_link_is_welded_to_world_not_free_by_default():
    d = ui.describe_model(ui.try_compile(URDF)["MjModel.from_xml_path"].model)
    assert not d.root_has_free_joint
    assert "base_link" not in d.bodies          # fused into world
    assert d.body_masses["world"] == 0.0        # base_link mass (2.0 kg) lost
    assert "caster" not in d.bodies             # fixed-joint child fused too


def test_fusestatic_false_via_urdf_mujoco_extension_is_honoured(proj):
    p = variant(proj, "nofuse.urdf", lambda t: t.replace(
        'discardvisual="false"', 'discardvisual="false" fusestatic="false"'))
    res = assert_ok_both(p)
    d = ui.describe_model(res[ROUTES[0]].model)
    assert d.bodies == ["world", "base_link", "left_wheel", "right_wheel", "caster"]
    assert d.body_masses["base_link"] == 2.0
    assert not d.root_has_free_joint            # still no free joint
    assert [j.type for j in d.joints] == ["hinge", "hinge"]


def test_spec_fusestatic_false_plus_free_joint_gives_free_base():
    m = ui.compile_with_free_base(URDF)
    d = ui.describe_model(m)
    assert d.root_has_free_joint
    assert d.n_actuators == 0
    assert m.nq == 7 + 2
    assert d.body_masses["base_link"] == 2.0


def test_free_base_model_steps_and_rests_on_floor():
    m = ui.compile_with_free_base(URDF, floor=True)
    data = mujoco.MjData(m)
    for _ in range(1500):
        mujoco.mj_step(m, data)
    assert np.all(np.isfinite(data.qpos))
    # Base origin is at wheel-axle height minus wheel radius = floor level.
    assert abs(data.qpos[2]) < 0.01             # resting on wheels, not fallen through


def test_file_on_disk_unchanged_by_spec_edit():
    before = URDF.read_bytes()
    ui.compile_with_free_base(URDF)
    assert URDF.read_bytes() == before


# ---- extension and unsupported tags ----------------------------------------

def test_transmission_and_gazebo_tags_are_silently_ignored(proj):
    stripped = variant(proj, "strip.urdf", lambda t: re.sub(
        r"<transmission.*?</transmission>|<gazebo.*?</gazebo>", "", t, flags=re.S))
    a = ui.describe_model(models(URDF)[ROUTES[0]].model)
    b = ui.describe_model(assert_ok_both(stripped)[ROUTES[0]].model)
    assert a == b and a.n_actuators == 0        # transmission did not create an actuator


def test_without_mujoco_extension_meshdir_and_discardvisual_defaults_apply(proj):
    full = ui.describe_model(models(URDF)[ROUTES[0]].model)
    nomj = variant(proj, "nomj.urdf", lambda t: re.sub(
        r"<mujoco>.*?</mujoco>", "", t, flags=re.S))
    # Without the extension MuJoCo discards visual geoms by default, so the
    # mesh (visual only) is never loaded and compilation succeeds with fewer geoms.
    res = assert_ok_both(nomj)
    for route in ROUTES:
        assert ui.describe_model(res[route].model).n_geoms < full.n_geoms


def test_mujoco_extension_meshdir_is_honoured(proj):
    p = variant(proj, "badmeshdir.urdf", lambda t: t.replace(
        'meshdir="urdf_assets"', 'meshdir="nonexistent"'))
    assert_fails_both(p, r"Error opening file 'nonexistent/chassis_visual\.stl'")


def test_discardvisual_true_drops_visual_geoms_and_mesh(proj):
    p = variant(proj, "dv.urdf", lambda t: t.replace(
        'discardvisual="false"', 'discardvisual="true"'))
    d = ui.describe_model(assert_ok_both(p)[ROUTES[0]].model)
    full = ui.describe_model(models(URDF)[ROUTES[0]].model)
    assert d.n_geoms == 4 and full.n_geoms == 8


def test_collision_geoms_collide_visual_geoms_do_not_and_no_floor():
    m = models(URDF)[ROUTES[0]].model
    coll = [i for i in range(m.ngeom) if m.geom_contype[i] == 1]
    vis = [i for i in range(m.ngeom) if m.geom_contype[i] == 0]
    assert len(coll) == 4 and len(vis) == 4      # visual geoms: contype 0, group 1
    assert m.nexclude == 0 and m.npair == 0
    assert not (m.geom_type == int(mujoco.mjtGeom.mjGEOM_PLANE)).any()  # no floor


def test_mimic_becomes_a_joint_equality_constraint(proj):
    p = variant(proj, "mimic.urdf", lambda t: t.replace(
        '<axis xyz="0 1 0"/>\n  </joint>\n  <joint name="right_wheel_joint"',
        '<axis xyz="0 1 0"/><mimic joint="right_wheel_joint"/>\n  </joint>\n'
        '  <joint name="right_wheel_joint"', 1))
    assert "<mimic" in p.read_text()
    d = ui.describe_model(assert_ok_both(p)[ROUTES[0]].model)
    assert d.n_equality == 1                    # honoured, not ignored
    m = assert_ok_both(p)[ROUTES[0]].model
    assert int(m.eq_type[0]) == int(mujoco.mjtEq.mjEQ_JOINT)


# ---- joint variants (observed, narrow) -------------------------------------

def test_revolute_with_limit_is_limited_hinge(proj):
    p = variant(proj, "rev.urdf", lambda t: t.replace(
        'type="continuous"', 'type="revolute"', 1).replace(
        '<axis xyz="0 1 0"/>',
        '<axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/>', 1))
    j = ui.describe_model(assert_ok_both(p)[ROUTES[0]].model).joints[0]
    assert (j.type, j.limited, j.range) == ("hinge", True, (-1.0, 1.0))


def test_revolute_without_limit_tag_loads_unlimited_without_error(proj):
    p = variant(proj, "revnl.urdf", lambda t: t.replace(
        'type="continuous"', 'type="revolute"', 1))
    j = ui.describe_model(assert_ok_both(p)[ROUTES[0]].model).joints[0]
    assert j.type == "hinge" and not j.limited


def test_missing_axis_defaults_to_x(proj):
    p = variant(proj, "noaxis.urdf", lambda t: t.replace('<axis xyz="0 1 0"/>', "", 1))
    j = ui.describe_model(assert_ok_both(p)[ROUTES[0]].model).joints[0]
    assert j.axis == (1.0, 0.0, 0.0)


@pytest.mark.parametrize("kind,expected", [
    ("floating", {"free"}), ("planar", {"slide", "hinge"}), ("prismatic", {"slide"})])
def test_floating_planar_prismatic_load_but_are_only_smoke_checked(proj, kind, expected):
    def edit(t):
        t = t.replace('type="fixed"', f'type="{kind}"')
        if kind == "prismatic":
            t = t.replace(
                '<origin xyz="-0.12 0 0.02" rpy="0 0 0"/>',
                '<origin xyz="-0.12 0 0.02"/><axis xyz="0 0 1"/>'
                '<limit lower="0" upper="0.1" effort="1" velocity="1"/>')
        return t
    p = variant(proj, f"{kind}.urdf", edit)
    d = ui.describe_model(assert_ok_both(p)[ROUTES[0]].model)
    assert expected <= {j.type for j in d.joints}
    assert "caster" in d.bodies                  # no longer fused away


# ---- inertial / mass --------------------------------------------------------

def test_moving_link_without_inertial_gets_mass_from_geometry(proj):
    p = variant(proj, "noinertial.urdf", lambda t: re.sub(
        r'(<link name="left_wheel">)\s*<inertial>.*?</inertial>', r"\1", t,
        count=1, flags=re.S))
    d = ui.describe_model(assert_ok_both(p)[ROUTES[0]].model)
    assert d.body_masses["left_wheel"] > 0.0
    assert d.body_masses["left_wheel"] != 0.2


def test_zero_mass_moving_link_is_rejected(proj):
    p = variant(proj, "zeromass.urdf", lambda t: t.replace(
        '<mass value="0.2"/>', '<mass value="0"/>', 1))
    assert_fails_both(
        p, r"mass and inertia of moving bodies must be larger than mjMINVAL"
           r".*left_wheel")


def test_no_inertial_no_geometry_moving_link_is_rejected(proj):
    p = variant(proj, "ghost.urdf", lambda t: t.replace(
        "</robot>",
        '<link name="ghost"/><joint name="gj" type="continuous">'
        '<parent link="base_link"/><child link="ghost"/><axis xyz="0 0 1"/>'
        "</joint></robot>"))
    assert_fails_both(p, r"mass and inertia of moving bodies.*ghost")


# ---- negative cases ---------------------------------------------------------

def test_malformed_xml_is_rejected(proj):
    p = variant(proj, "bad.urdf", lambda t: t.replace("</robot>", ""))
    assert_fails_both(p, r"XML parse error")


def test_missing_mesh_file_is_rejected(proj):
    p = variant(proj, "nomesh.urdf", lambda t: t.replace(
        "chassis_visual.stl", "nope.stl"))
    assert_fails_both(p, r"Error opening file 'urdf_assets/nope\.stl'")


def test_unknown_joint_type_is_rejected(proj):
    p = variant(proj, "badjoint.urdf", lambda t: t.replace(
        'type="fixed"', 'type="wobbly"'))
    assert_fails_both(p, r"invalid joint type in URDF joint definition")


def test_joint_with_unknown_parent_link_is_rejected(proj):
    p = variant(proj, "noparent.urdf", lambda t: t.replace(
        '<parent link="base_link"/><child link="caster"/>',
        '<parent link="nosuch"/><child link="caster"/>'))
    assert_fails_both(p, r"URDF joint parent or child missing")


def test_zero_length_joint_axis_is_rejected(proj):
    p = variant(proj, "zeroaxis.urdf", lambda t: t.replace(
        '<axis xyz="0 1 0"/>', '<axis xyz="0 0 0"/>', 1))
    assert_fails_both(p, r"axis too small in joint")


def test_package_uri_mesh_is_rejected_by_mujoco(proj):
    p = variant(proj, "pkg.urdf", lambda t: t.replace(
        "chassis_visual.stl", "package://tiny/urdf_assets/chassis_visual.stl"))
    assert_fails_both(p, r"Error opening file 'package:/")


def test_file_uri_mesh_is_rejected_by_mujoco(proj):
    p = variant(proj, "fileuri.urdf", lambda t: t.replace(
        "chassis_visual.stl", f"file://{proj}/urdf_assets/chassis_visual.stl"))
    assert_fails_both(p, r"Error opening file 'file:")


def test_absolute_mesh_path_is_loaded_by_mujoco_so_importer_must_reject(proj):
    """MuJoCo reads an absolute path. NAVTRACE's path check must reject it first."""
    p = variant(proj, "abs.urdf", lambda t: t.replace(
        "chassis_visual.stl", str(proj / "urdf_assets" / "chassis_visual.stl")))
    assert_ok_both(p)


def test_parent_traversal_mesh_path_is_loaded_by_mujoco_so_importer_must_reject(proj):
    outside = proj.parent / "outside"
    outside.mkdir()
    shutil.copy(STL, outside / "o.stl")
    p = variant(proj, "trav.urdf", lambda t: t.replace(
        "chassis_visual.stl", "../../outside/o.stl"))
    res = assert_ok_both(p)
    assert res[ROUTES[0]].model.nmesh == 1


def test_link_cycle_is_rejected_with_a_misleading_message(proj):
    p = variant(proj, "cycle.urdf", lambda t: t.replace(
        "</robot>", '<joint name="cy" type="fixed"><parent link="caster"/>'
        '<child link="base_link"/></joint></robot>'))
    assert_fails_both(p, r"URDF body not found")


def test_second_root_link_is_not_rejected_and_becomes_static_world_geometry(proj):
    p = variant(proj, "roots.urdf", lambda t: t.replace(
        "</robot>",
        '<link name="r2"><inertial><mass value="1"/><inertia ixx="1" ixy="0" '
        'ixz="0" iyy="1" iyz="0" izz="1"/></inertial><collision><geometry>'
        '<sphere radius="0.1"/></geometry></collision></link></robot>'))
    base = models(URDF)[ROUTES[0]].model
    m = assert_ok_both(p)[ROUTES[0]].model
    d = ui.describe_model(m)
    assert "r2" not in d.bodies and m.ngeom == base.ngeom + 1


# ---- derived MJCF string ----------------------------------------------------

def test_derived_mjcf_string_needs_mesh_assets_supplied(proj, monkeypatch):
    spec = mujoco.MjSpec.from_file(str(proj / "robot.urdf"))
    spec.compiler.fusestatic = False
    spec.body("base_link").add_freejoint()
    xml = spec.to_xml()
    assert "urdf_assets" in xml and "free" in xml
    monkeypatch.chdir(proj.parent)                  # not the project directory
    with pytest.raises(ValueError,
                       match="Error opening file 'urdf_assets/chassis_visual.stl'"):
        mujoco.MjModel.from_xml_string(xml)
    assets = {"chassis_visual.stl": STL.read_bytes()}
    m = mujoco.MjModel.from_xml_string(xml, assets)
    assert m.nq == 9 and m.nu == 0
