"""Top-down outlines of the obstacle geoms in a model, for drawing only. Not used by the control profile,
which has no obstacle sensing and no planning."""
from __future__ import annotations

import math

import mujoco


def obstacle_outlines(model: mujoco.MjModel) -> list[list[list[float]]]:
    """Return one polygon (list of [x, y]) per geom whose name starts with 'obstacle' (boxes and cylinders)."""
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    out: list[list[list[float]]] = []
    for gid in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
        if not name.startswith("obstacle"):
            continue
        pos, mat, size = data.geom_xpos[gid], data.geom_xmat[gid].reshape(3, 3), model.geom_size[gid]
        gtype = int(model.geom_type[gid])
        if gtype == int(mujoco.mjtGeom.mjGEOM_BOX):
            pts = [(sx * size[0], sy * size[1]) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            out.append([[round(float(pos[0] + mat[0, 0] * a + mat[0, 1] * b), 4), round(float(pos[1] + mat[1, 0] * a + mat[1, 1] * b), 4)] for a, b in pts])
        elif gtype in (int(mujoco.mjtGeom.mjGEOM_CYLINDER), int(mujoco.mjtGeom.mjGEOM_SPHERE), int(mujoco.mjtGeom.mjGEOM_CAPSULE)):
            r = float(size[0])
            out.append([[round(float(pos[0]) + r * math.cos(t * math.pi / 8), 4), round(float(pos[1]) + r * math.sin(t * math.pi / 8), 4)] for t in range(16)])
    return out
