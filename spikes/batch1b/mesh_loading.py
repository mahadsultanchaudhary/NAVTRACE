"""Batch 1B task 3.2 spike: how the pinned MuJoCo loads STL and OBJ meshes.

Standard library plus mujoco/numpy only. Everything here writes small files into a
directory the caller supplies (tests use tmp_path). Nothing is executed from the
files; MuJoCo only parses them. This module documents raw MuJoCo behaviour. It is not
the NAVTRACE importer, which must reject bad paths BEFORE compiling.
"""
from __future__ import annotations

import math
import struct
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence

import mujoco

Vec = tuple[float, float, float]
Tri = tuple[Vec, Vec, Vec]

# ---------------------------------------------------------------- geometry

CUBE_VERTS: list[Vec] = [(x, y, z) for x in (-.5, .5) for y in (-.5, .5) for z in (-.5, .5)]
# faces by vertex index (counter-clockwise seen from outside), as triangles
_CUBE_QUADS = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
CUBE_QUADS = _CUBE_QUADS


def quads_to_tris(quads: Iterable[Sequence[int]]) -> list[tuple[int, int, int]]:
    out: list[tuple[int, int, int]] = []
    for q in quads:
        for i in range(1, len(q) - 1):
            out.append((q[0], q[i], q[i + 1]))
    return out


def cube_tris(size: float = 1.0, center: Vec = (0.0, 0.0, 0.0)) -> list[Tri]:
    v = [(x * size + center[0], y * size + center[1], z * size + center[2]) for x, y, z in CUBE_VERTS]
    return [(v[a], v[b], v[c]) for a, b, c in quads_to_tris(CUBE_QUADS)]


def tetra_tris() -> list[Tri]:
    p = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)]
    f = [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]
    return [(p[a], p[b], p[c]) for a, b, c in f]


def l_shape_tris() -> list[Tri]:
    """Non-convex L-shaped prism: union of two boxes, built as one closed surface.

    Two overlapping cubes are enough to be non-convex; surfaces need not be watertight
    for MuJoCo, so this is simply the triangles of both cubes.
    """
    return _box_tris((-0.5, -0.5, -0.5), (1.5, 0.5, 0.0)) + _box_tris((-0.5, -0.5, 0.0), (0.0, 0.5, 1.5))


def _box_tris(lo: Vec, hi: Vec) -> list[Tri]:
    v = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    return [(v[a], v[b], v[c]) for a, b, c in quads_to_tris(CUBE_QUADS)]


def concave_bowl_tris(n: int = 16, radius: float = 1.0, depth: float = 0.5) -> list[Tri]:
    """Open bowl (a spherical cap seen from inside): strongly non-convex, open surface."""
    verts: list[Vec] = [(0.0, 0.0, 0.0)]
    rings = 4
    for r in range(1, rings + 1):
        rr = radius * r / rings
        z = depth * (rr / radius) ** 2
        for k in range(n):
            a = 2 * math.pi * k / n
            verts.append((rr * math.cos(a), rr * math.sin(a), z))
    tris: list[Tri] = []
    for k in range(n):
        tris.append((verts[0], verts[1 + (k + 1) % n], verts[1 + k]))
    for r in range(1, rings):
        b0, b1 = 1 + (r - 1) * n, 1 + r * n
        for k in range(n):
            k2 = (k + 1) % n
            tris.append((verts[b0 + k], verts[b0 + k2], verts[b1 + k]))
            tris.append((verts[b0 + k2], verts[b1 + k2], verts[b1 + k]))
    return tris


def uv_sphere(n_lat: int, n_lon: int, radius: float = 0.5) -> tuple[list[Vec], list[tuple[int, int, int]]]:
    """Indexed UV sphere. faces = 2 * n_lon * (n_lat - 1)."""
    verts: list[Vec] = [(0.0, 0.0, radius)]
    for i in range(1, n_lat):
        th = math.pi * i / n_lat
        for j in range(n_lon):
            ph = 2 * math.pi * j / n_lon
            verts.append((radius * math.sin(th) * math.cos(ph), radius * math.sin(th) * math.sin(ph),
                          radius * math.cos(th)))
    verts.append((0.0, 0.0, -radius))
    faces: list[tuple[int, int, int]] = []
    for j in range(n_lon):
        faces.append((0, 1 + j, 1 + (j + 1) % n_lon))
    for i in range(n_lat - 2):
        a, b = 1 + i * n_lon, 1 + (i + 1) * n_lon
        for j in range(n_lon):
            j2 = (j + 1) % n_lon
            faces.append((a + j, b + j, b + j2))
            faces.append((a + j, b + j2, a + j2))
    last = len(verts) - 1
    base = 1 + (n_lat - 2) * n_lon
    for j in range(n_lon):
        faces.append((last, base + (j + 1) % n_lon, base + j))
    return verts, faces


# ---------------------------------------------------------------- writers


def _normal(t: Tri) -> Vec:
    (ax, ay, az), (bx, by, bz), (cx, cy, cz) = t
    ux, uy, uz = bx - ax, by - ay, bz - az
    vx, vy, vz = cx - ax, cy - ay, cz - az
    n = (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx)
    m = math.sqrt(sum(c * c for c in n)) or 1.0
    return (n[0] / m, n[1] / m, n[2] / m)


def stl_binary_bytes(tris: Sequence[Tri], header: bytes = b"navtrace spike") -> bytes:
    out = bytearray(header.ljust(80, b" ")[:80])
    out += struct.pack("<I", len(tris))
    for t in tris:
        out += struct.pack("<3f", *_normal(t))
        for v in t:
            out += struct.pack("<3f", *v)
        out += b"\x00\x00"
    return bytes(out)


def stl_ascii_bytes(tris: Sequence[Tri], name: str = "spike") -> bytes:
    lines = [f"solid {name}"]
    for t in tris:
        n = _normal(t)
        lines.append(f"  facet normal {n[0]:.9g} {n[1]:.9g} {n[2]:.9g}")
        lines.append("    outer loop")
        for v in t:
            lines.append(f"      vertex {v[0]:.9g} {v[1]:.9g} {v[2]:.9g}")
        lines.append("    endloop")
        lines.append("  endfacet")
    lines.append(f"endsolid {name}")
    return ("\n".join(lines) + "\n").encode("ascii")


def obj_bytes(verts: Sequence[Vec], faces: Sequence[Sequence[int | str]], *, extra: str = "") -> bytes:
    """faces use 1-based indices; entries may be ints or 'v/vt/vn' strings."""
    lines = [f"v {x:.9g} {y:.9g} {z:.9g}" for x, y, z in verts]
    if extra:
        lines.append(extra)
    for f in faces:
        lines.append("f " + " ".join(str(i) for i in f))
    return ("\n".join(lines) + "\n").encode("ascii")


def cube_obj(**kw) -> bytes:
    return obj_bytes(CUBE_VERTS, [[i + 1 for i in q] for q in kw.pop("quads", CUBE_QUADS)], **kw)


def cube_tri_obj() -> bytes:
    return obj_bytes(CUBE_VERTS, [[i + 1 for i in t] for t in quads_to_tris(CUBE_QUADS)])


def indexed_obj_bytes(verts: Sequence[Vec], faces: Sequence[Sequence[int]]) -> bytes:
    """faces are 0-based triangle indices."""
    return obj_bytes(verts, [[i + 1 for i in f] for f in faces])


# ---------------------------------------------------------------- project and compile


def mjcf_for_meshes(meshes: Sequence[tuple[str, str]], *, meshdir: str | None = None,
                    mesh_attrs: str = "", body: str = "", extra_assets: str = "",
                    ground: bool = True) -> str:
    """meshes: (name, file attribute value). Returns an MJCF string with one static geom per mesh."""
    cdir = f' meshdir="{meshdir}"' if meshdir is not None else ""
    assets = "\n".join(f'    <mesh name="{n}" file="{f}" {mesh_attrs}/>' for n, f in meshes)
    geoms = "\n".join(f'    <geom name="g_{n}" type="mesh" mesh="{n}" pos="{2*i} 0 0"/>'
                      for i, (n, _) in enumerate(meshes))
    floor = '<geom name="floor" type="plane" size="5 5 .1"/>' if ground else ""
    return f"""<mujoco>
  <compiler{cdir}/>
  <asset>
{assets}
{extra_assets}
  </asset>
  <worldbody>
    {floor}
{geoms}
{body}
  </worldbody>
</mujoco>
"""


def write_project(project: Path, files: dict[str, bytes], xml: str, xml_name: str = "model.xml") -> Path:
    """Write files (relative names, may contain subdirectories) and the model XML."""
    project.mkdir(parents=True, exist_ok=True)
    for rel, data in files.items():
        p = project / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(data)
    xml_path = project / xml_name
    xml_path.write_text(xml, encoding="utf-8")
    return xml_path


@dataclass
class CompileOutcome:
    ok: bool
    error: str = ""
    nmesh: int = 0
    nmeshvert: int = 0
    nmeshface: int = 0
    seconds: float = 0.0
    model: object | None = None


def try_compile(xml_path: Path) -> CompileOutcome:
    """Compile with mujoco and return the model or the exact error text."""
    t0 = time.perf_counter()
    try:
        m = mujoco.MjModel.from_xml_path(str(xml_path))
    except Exception as exc:  # MuJoCo raises ValueError with the compiler message
        return CompileOutcome(False, f"{type(exc).__name__}: {exc}", seconds=time.perf_counter() - t0)
    dt = time.perf_counter() - t0
    return CompileOutcome(True, "", int(m.nmesh), int(m.nmeshvert), int(m.nmeshface), dt, m)


def try_compile_string(xml: str, assets: dict[str, bytes] | None = None) -> CompileOutcome:
    """Compile from a string, optionally with an in-memory asset dictionary (no filesystem)."""
    t0 = time.perf_counter()
    try:
        m = mujoco.MjModel.from_xml_string(xml, assets or {})
    except Exception as exc:
        return CompileOutcome(False, f"{type(exc).__name__}: {exc}", seconds=time.perf_counter() - t0)
    return CompileOutcome(True, "", int(m.nmesh), int(m.nmeshvert), int(m.nmeshface),
                          time.perf_counter() - t0, m)


def load_single_mesh(project: Path, rel_file: str, data: bytes, *, meshdir: str | None = None,
                     mesh_attrs: str = "", file_attr: str | None = None) -> CompileOutcome:
    """Write one mesh file at project/rel_file and compile a model that references it.

    file_attr is the value used in the MJCF `file` attribute (defaults to rel_file, or to the
    path relative to meshdir when meshdir is given).
    """
    attr = file_attr if file_attr is not None else rel_file
    xml = mjcf_for_meshes([("m", attr)], meshdir=meshdir, mesh_attrs=mesh_attrs)
    xml_path = write_project(project, {rel_file: data}, xml)
    return try_compile(xml_path)


def drop_test(model, body_xml_name: str = "ball", steps: int = 1500) -> dict:
    """Step a model and return final ball height and whether any ball contact occurred."""
    d = mujoco.MjData(model)
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_xml_name)
    contacted = False
    for _ in range(steps):
        mujoco.mj_step(model, d)
        if d.ncon:
            contacted = True
    return {"z": float(d.xpos[bid][2]), "contacted": contacted, "ncon": int(d.ncon)}
