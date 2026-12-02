"""Batch 1B task 3.1: investigate URDF import under the pinned MuJoCo.

Spike code only. It reads a URDF as text and hands it to MuJoCo's parser; it
never executes anything from the file. Results are plain data (no exceptions
escape ``try_compile``). Findings are in ``urdf_import_findings.md``.

Nothing here claims general URDF support: it reports what happened for the
specific files given to it.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import mujoco

JOINT_TYPE_NAMES = {
    int(mujoco.mjtJoint.mjJNT_FREE): "free",
    int(mujoco.mjtJoint.mjJNT_BALL): "ball",
    int(mujoco.mjtJoint.mjJNT_SLIDE): "slide",
    int(mujoco.mjtJoint.mjJNT_HINGE): "hinge",
}


@dataclass
class LoadResult:
    """Outcome of one loading route. ``error`` is MuJoCo's text on failure."""

    route: str
    ok: bool
    error: str | None = None
    model: Any = field(default=None, repr=False)


@dataclass
class JointInfo:
    name: str
    type: str
    axis: tuple[float, float, float]
    limited: bool
    range: tuple[float, float]
    body: str


@dataclass
class ModelDescription:
    bodies: list[str]
    body_masses: dict[str, float]
    joints: list[JointInfo]
    n_actuators: int
    n_geoms: int
    n_meshes: int
    n_equality: int
    root_has_free_joint: bool


def try_compile(path: str | Path) -> dict[str, LoadResult]:
    """Compile ``path`` through both MuJoCo routes; never raises."""
    out: dict[str, LoadResult] = {}
    p = str(path)
    try:
        out["MjModel.from_xml_path"] = LoadResult(
            "MjModel.from_xml_path", True, model=mujoco.MjModel.from_xml_path(p))
    except Exception as exc:  # MuJoCo raises ValueError with its message
        out["MjModel.from_xml_path"] = LoadResult(
            "MjModel.from_xml_path", False, str(exc))
    try:
        spec = mujoco.MjSpec.from_file(p)
        out["MjSpec.from_file"] = LoadResult(
            "MjSpec.from_file", True, model=spec.compile())
    except Exception as exc:
        out["MjSpec.from_file"] = LoadResult("MjSpec.from_file", False, str(exc))
    return out


def _name(model: Any, kind: Any, idx: int) -> str:
    return mujoco.mj_id2name(model, kind, idx) or f"<unnamed {idx}>"


def describe_model(model: Any) -> ModelDescription:
    """List bodies, joints (name, type, axis, limits), counts from a compiled model."""
    bodies = [_name(model, mujoco.mjtObj.mjOBJ_BODY, i) for i in range(model.nbody)]
    joints = []
    for j in range(model.njnt):
        joints.append(JointInfo(
            name=_name(model, mujoco.mjtObj.mjOBJ_JOINT, j),
            type=JOINT_TYPE_NAMES[int(model.jnt_type[j])],
            axis=tuple(float(x) for x in model.jnt_axis[j]),
            limited=bool(model.jnt_limited[j]),
            range=(float(model.jnt_range[j][0]), float(model.jnt_range[j][1])),
            body=bodies[int(model.jnt_bodyid[j])],
        ))
    root_free = any(
        int(model.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE)
        and int(model.body_parentid[model.jnt_bodyid[j]]) == 0
        for j in range(model.njnt))
    return ModelDescription(
        bodies=bodies,
        body_masses={b: float(model.body_mass[i]) for i, b in enumerate(bodies)},
        joints=joints,
        n_actuators=int(model.nu),
        n_geoms=int(model.ngeom),
        n_meshes=int(model.nmesh),
        n_equality=int(model.neq),
        root_has_free_joint=root_free,
    )


def compile_with_free_base(path: str | Path, base_body: str = "base_link",
                           floor: bool = False) -> Any:
    """Return a compiled model whose URDF root link is a free body.

    A URDF root link is welded to the world by MuJoCo. This keeps the link as a
    body (``fusestatic=False`` set on the spec) and adds a free joint to it in
    memory. The file on disk is not modified. Optionally adds a plane geom.
    """
    spec = mujoco.MjSpec.from_file(str(path))
    spec.compiler.fusestatic = False
    spec.body(base_body).add_freejoint()
    if floor:
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE,
                                size=[5.0, 5.0, 0.1])
    return spec.compile()


def tiny_tetra_stl_bytes(scale: float = 0.1) -> bytes:
    """Binary STL of a tetrahedron, built with the standard library only."""
    v = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)]
    tris = [(v[0], v[2], v[1]), (v[0], v[1], v[3]),
            (v[1], v[2], v[3]), (v[0], v[3], v[2])]
    buf = bytearray(b"navtrace tiny".ljust(80, b"\0"))
    buf += struct.pack("<I", len(tris))
    for tri in tris:
        buf += struct.pack("<3f", 0, 0, 0)  # normal (ignored by MuJoCo)
        for vert in tri:
            buf += struct.pack("<3f", *(c * scale for c in vert))
        buf += b"\0\0"
    return bytes(buf)
