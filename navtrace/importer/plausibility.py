"""Plausibility check of the wheel radius and wheel separation the developer entered.

The entered values are compared with what can be measured on the compiled model:

- Wheel radius: the radius of the geometry attached to each confirmed wheel body, when every geom on
  that body is a cylinder, sphere or capsule (the radius is `geom_size[0]`). With no geom, or any other
  shape (box, mesh, ellipsoid, plane, ...), the radius is not measured and no warning is given.
- Wheel separation: the distance between the two wheel joints' anchor positions along the base y axis.
  A measured separation of zero is not used.

A difference of more than `tolerance` (a fraction of the measured value; default 0.25, a placeholder
pending approval, configurable) gives a warning with the measured value. It is a warning, not a
rejection: the developer can use their own values after a second explicit confirmation. A value that
passes this check is NOT verified; it only lies close to what the model's geometry suggests. Collision
geometry, tyre deformation or an intentionally different effective radius can all make the entered
value correct.

Results are data (`PlausibilityResult`). Nothing is raised for a normal model.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import mujoco

from navtrace.importer.inspector import joint_frame_in_body

DEFAULT_TOLERANCE = 0.25  # fraction of the measured value; placeholder, pending approval
_SHAPES = {int(mujoco.mjtGeom.mjGEOM_SPHERE): "sphere", int(mujoco.mjtGeom.mjGEOM_CAPSULE): "capsule",
           int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder"}
_SIDE = {"left_joint": "left", "right_joint": "right"}


@dataclass(frozen=True)
class PlausibilityWarning:
    field: str  # "wheel_radius_m" or "wheel_separation_m"
    side: str | None  # "left" or "right" for the radius; None for the separation
    entered: float
    measured: float
    relative_difference: float
    message: str

    def to_dict(self) -> dict[str, Any]:
        return {"field": self.field, "side": self.side, "entered": self.entered, "measured": self.measured,
                "relative_difference": self.relative_difference, "message": self.message}


@dataclass
class PlausibilityResult:
    tolerance: float
    warnings: list[PlausibilityWarning] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)  # what could not be measured
    measured: dict[str, Any] = field(default_factory=dict)

    @property
    def has_warnings(self) -> bool:
        return bool(self.warnings)

    def to_dict(self) -> dict[str, Any]:
        return {"tolerance": self.tolerance, "warnings": [w.to_dict() for w in self.warnings],
                "notes": list(self.notes), "measured": dict(self.measured)}


def tolerance_problem(tolerance: object) -> str | None:
    if isinstance(tolerance, bool) or not isinstance(tolerance, (int, float)) or not math.isfinite(tolerance) or not 0 < tolerance <= 10:
        return "The plausibility tolerance must be a number above 0 and at most 10 (a fraction; 0.25 means 25%)."
    return None


def _pct(x: float) -> str:
    return f"{x * 100:.3g}%"


def _times(ratio: float) -> str:
    """A ratio of 2 or more, rounded to two significant figures: 159 becomes '160'."""
    v = float(f"{ratio:.2g}")
    return f"{int(v):,}" if v >= 100 else f"{v:g}"


def _gap_text(entered: float, measured: float, diff: float, reference: str) -> str:
    """Readable gap. Under 100 percent: 'differs from ... by 25%'. From 100 percent up, the entered value is at
    least twice the measured one: 'is about 160 times larger than ...' (a value below the measured one cannot
    differ by 100 percent or more, so it always uses the percent form)."""
    if diff < 1:
        return f"differs from {reference} by {_pct(diff)}"
    return f"is about {_times(entered / measured)} times larger than {reference}"


def measure_wheel_radius(model: Any, joint_id: int) -> tuple[float | None, str]:
    """Return (radius in metres, shape description) or (None, reason it cannot be measured)."""
    body = int(model.jnt_bodyid[joint_id])
    bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body) or f"body {body}"
    geoms = [g for g in range(int(model.ngeom)) if int(model.geom_bodyid[g]) == body]
    if not geoms:
        return None, f"the wheel body '{bname}' has no geometry"
    radii: list[float] = []
    for g in geoms:
        if int(model.geom_type[g]) not in _SHAPES:
            return None, f"the wheel body '{bname}' has a shape that is not a cylinder, sphere or capsule"
        radii.append(float(model.geom_size[g][0]))
    r = max(radii)
    if not math.isfinite(r) or r <= 0:
        return None, f"the wheel body '{bname}' has no usable radius"
    return r, _SHAPES[int(model.geom_type[geoms[0]])]


def check_plausibility(model: Any, left_joint: str, right_joint: str, base_body: str,
                       radius_m: float, separation_m: float, tolerance: float = DEFAULT_TOLERANCE) -> PlausibilityResult:
    """Compare the entered radius and separation with the compiled model. Assumes the gate has passed."""
    result = PlausibilityResult(tolerance=tolerance)
    problem = tolerance_problem(tolerance)
    if problem is not None:
        raise ValueError(problem)
    jids = {f: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for f, n in (("left_joint", left_joint), ("right_joint", right_joint))}
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, base_body)
    if min(jids.values()) < 0 or base < 0:
        result.notes.append("The wheel radius and separation could not be compared with the model because a joint or the base body was not found.")
        return result

    for fld, jid in jids.items():
        side = _SIDE[fld]
        measured, why = measure_wheel_radius(model, jid)
        if measured is None:
            result.notes.append(f"The {side} wheel radius could not be measured: {why}. NAVTRACE did not compare your radius with the model.")
            continue
        result.measured[f"{side}_wheel_radius_m"] = measured
        diff = abs(radius_m - measured) / measured
        if diff > tolerance:
            result.warnings.append(PlausibilityWarning(
                "wheel_radius_m", side, float(radius_m), measured, diff,
                f"The wheel radius you entered ({radius_m:g} m) "
                + _gap_text(radius_m, measured, diff, f"the radius of the {side} wheel's {why} geometry in the model ({measured:g} m)")
                + f", more than the {_pct(tolerance)} this check allows."))

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    ys = [float(joint_frame_in_body(model, data, base, jid)[1][1]) for jid in jids.values()]
    sep = abs(ys[0] - ys[1])
    if not math.isfinite(sep) or sep <= 0:
        result.notes.append("The wheel separation could not be measured: the two wheel joints are at the same position along the base y axis. "
                            "NAVTRACE did not compare your separation with the model.")
    else:
        result.measured["wheel_separation_m"] = sep
        diff = abs(separation_m - sep) / sep
        if diff > tolerance:
            result.warnings.append(PlausibilityWarning(
                "wheel_separation_m", None, float(separation_m), sep, diff,
                f"The wheel separation you entered ({separation_m:g} m) "
                + _gap_text(separation_m, sep, diff, f"the distance between the two wheel joints along the base y axis in the model ({sep:g} m)")
                + f", more than the {_pct(tolerance)} this check allows."))
    return result
