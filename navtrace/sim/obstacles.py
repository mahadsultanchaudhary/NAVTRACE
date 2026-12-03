"""Top-down outlines of the obstacle geoms in a model, for drawing only. Not used by the control profile,
which has no obstacle sensing and no planning."""
from __future__ import annotations

import math

import mujoco


def _in_subtree(model: mujoco.MjModel, body_id: int, root_id: int) -> bool:
    while body_id > 0:
        if body_id == root_id:
            return True
        body_id = int(model.body_parentid[body_id])
    return False


MAX_DRAWN_EXTENT_M = 100.0   # a larger box is a floor or a sky box, not an obstacle


def obstacle_outlines(model: mujoco.MjModel, draw_all_static: bool = False,
                      robot_base_body: str | None = None) -> list[list[list[float]]]:
    """Return one polygon (list of [x, y]) per geom whose name starts with 'obstacle' (boxes and cylinders).

    With `draw_all_static` (imported models) other box, cylinder, sphere and capsule geoms are drawn too, except
    geoms on the robot's base body or its descendants and geoms larger than 100 m across."""
    base_id = -1
    if draw_all_static and robot_base_body:
        base_id = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, robot_base_body))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    out: list[list[list[float]]] = []
    for gid in range(model.ngeom):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gid) or ""
        if not name.startswith("obstacle"):
            if not draw_all_static or int(model.geom_bodyid[gid]) == 0 and int(model.geom_type[gid]) == int(mujoco.mjtGeom.mjGEOM_PLANE):
                continue
            if base_id >= 0 and _in_subtree(model, int(model.geom_bodyid[gid]), base_id):
                continue
            if float(max(model.geom_size[gid][:2])) * 2.0 > MAX_DRAWN_EXTENT_M:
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
