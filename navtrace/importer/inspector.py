"""Model_Inspector: list a compiled model's elements and suggest control setup.

Reads a compiled MuJoCo model (data only). Wheel joints and base bodies are SUGGESTIONS
that need developer confirmation (Requirements 11.2, 11.4, 33.4, 33.10). NAVTRACE makes no
claim that every robot wheel configuration is identified automatically.

The Differential_Drive_Profile is never offered here. The inspector only says whether it
could be offered after the developer confirms the wheels and the compatibility gate passes
(see `urdf_actuators.py`). Results are data, not exceptions.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any

import mujoco
import numpy as np

SUGGESTION_NOTE = "Suggestion only. The developer must confirm this choice."
AXIS_LATERAL_MIN = 0.9  # |axis . base_y| needed to hint left or right

JOINT_TYPE_NAMES = {
    int(mujoco.mjtJoint.mjJNT_FREE): "free",
    int(mujoco.mjtJoint.mjJNT_BALL): "ball",
    int(mujoco.mjtJoint.mjJNT_SLIDE): "slide",
    int(mujoco.mjtJoint.mjJNT_HINGE): "hinge",
}
HINGE = int(mujoco.mjtJoint.mjJNT_HINGE)
FREE = int(mujoco.mjtJoint.mjJNT_FREE)
_TRN_JOINT = int(mujoco.mjtTrn.mjTRN_JOINT)


@dataclass(frozen=True)
class BodyInfo:
    name: str
    parent: str


@dataclass(frozen=True)
class JointInfo:
    name: str
    type: str
    body: str


@dataclass(frozen=True)
class ActuatorInfo:
    name: str
    transmission: str
    target: str


@dataclass(frozen=True)
class SensorInfo:
    name: str
    type: str


@dataclass(frozen=True)
class WheelCandidate:
    """A hinge joint that may be a drive wheel. Always needs developer confirmation."""

    joint: str
    body: str
    has_actuator: bool
    actuators: tuple[str, ...]
    side_hint: str | None  # "left" or "right" when the axis is along the base y axis
    requires_confirmation: bool = True
    note: str = SUGGESTION_NOTE


@dataclass(frozen=True)
class BaseBodyCandidate:
    name: str
    has_free_joint: bool
    mass_kg: float
    requires_confirmation: bool = True
    note: str = SUGGESTION_NOTE


@dataclass(frozen=True)
class DriveAvailability:
    """Whether the Differential_Drive_Profile could be offered after confirmation."""

    status: str  # "unavailable" or "needs_confirmation"
    reasons: tuple[str, ...]
    offered: bool = False  # the inspector never offers it; only a passed gate does


@dataclass(frozen=True)
class ModelSummary:
    bodies: tuple[BodyInfo, ...]
    joints: tuple[JointInfo, ...]
    actuators: tuple[ActuatorInfo, ...]
    sensors: tuple[SensorInfo, ...]
    wheel_candidates: tuple[WheelCandidate, ...]
    suggested_pair: tuple[str, str] | None  # (left, right) suggestion, needs confirmation
    base_body_candidates: tuple[BaseBodyCandidate, ...]
    differential_drive: DriveAvailability
    profiles_offered: tuple[str, ...]
    notes: tuple[str, ...] = field(default_factory=tuple)

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _name(model: Any, kind: Any, idx: int, label: str) -> str:
    n = mujoco.mj_id2name(model, kind, idx)
    return n if n else f"<unnamed {label} {idx}>"


def joint_frame_in_body(model: Any, data: Any, body_id: int, joint_id: int) -> tuple[np.ndarray, np.ndarray]:
    """Joint axis and anchor in the frame of body_id at the initial pose (after mj_forward)."""
    r = data.xmat[body_id].reshape(3, 3)
    axis = r.T @ data.xaxis[joint_id]
    anchor = r.T @ (data.xanchor[joint_id] - data.xpos[body_id])
    return axis, anchor


def _joint_actuators(model: Any) -> dict[int, list[str]]:
    out: dict[int, list[str]] = {}
    for i in range(int(model.nu)):
        if int(model.actuator_trntype[i]) == _TRN_JOINT:
            out.setdefault(int(model.actuator_trnid[i][0]), []).append(
                _name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i, "actuator")
            )
    return out


def _sensor_type(model: Any, i: int) -> str:
    try:
        return mujoco.mjtSensor(int(model.sensor_type[i])).name.removeprefix("mjSENS_").lower()
    except ValueError:
        return f"type {int(model.sensor_type[i])}"


def _wheel_candidates(model: Any, require_actuator: bool) -> list[WheelCandidate]:
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    attached = _joint_actuators(model)
    out: list[WheelCandidate] = []
    for jid in range(int(model.njnt)):
        if int(model.jnt_type[jid]) != HINGE:
            continue
        acts = attached.get(jid, [])
        if require_actuator and not acts:
            continue
        body_id = int(model.jnt_bodyid[jid])
        root = int(model.body_rootid[body_id])
        side: str | None = None
        if root > 0:
            axis, anchor = joint_frame_in_body(model, data, root, jid)
            if abs(axis[1]) >= AXIS_LATERAL_MIN and abs(anchor[1]) > 1e-9:
                side = "left" if anchor[1] > 0 else "right"
        out.append(
            WheelCandidate(
                joint=_name(model, mujoco.mjtObj.mjOBJ_JOINT, jid, "joint"),
                body=_name(model, mujoco.mjtObj.mjOBJ_BODY, body_id, "body"),
                has_actuator=bool(acts),
                actuators=tuple(acts),
                side_hint=side,
            )
        )
    return out


def _suggest_pair(cands: list[WheelCandidate]) -> tuple[str, str] | None:
    left = [c for c in cands if c.side_hint == "left"]
    right = [c for c in cands if c.side_hint == "right"]
    if len(left) == 1 and len(right) == 1:
        return left[0].joint, right[0].joint
    return None


def _base_candidates(model: Any) -> list[BaseBodyCandidate]:
    free_bodies = {
        int(model.jnt_bodyid[j]) for j in range(int(model.njnt)) if int(model.jnt_type[j]) == FREE
    }
    out = [
        BaseBodyCandidate(
            name=_name(model, mujoco.mjtObj.mjOBJ_BODY, b, "body"),
            has_free_joint=b in free_bodies,
            mass_kg=float(model.body_subtreemass[b]),
        )
        for b in range(1, int(model.nbody))
        if int(model.body_parentid[b]) == 0
    ]
    out.sort(key=lambda c: (not c.has_free_joint, -c.mass_kg, c.name))
    return out


def _availability(source_format: str, cands: list[WheelCandidate], nu: int) -> DriveAvailability:
    reasons: list[str] = []
    if len(cands) >= 2:
        if source_format == "URDF" and nu == 0:
            reasons.append(
                "This URDF has no actuators. Confirm the left and right wheel joints, then NAVTRACE adds "
                "two wheel velocity actuators to an in-memory copy. Differential drive is tested only for "
                "two driven wheels about the base y axis, and is offered only if the compatibility check passes."
            )
        else:
            reasons.append(
                "Confirm the left and right wheel joints. Differential drive is offered only if the "
                "compatibility check passes."
            )
        return DriveAvailability("needs_confirmation", tuple(reasons))
    if source_format == "URDF" and nu == 0:
        reasons.append(f"Found {len(cands)} hinge joint(s); two wheel joints are needed.")
    elif not cands:
        reasons.append("No hinge joint with an actuator was found, so no wheel joints can be suggested.")
    else:
        reasons.append("Only one hinge joint with an actuator was found; two wheel joints are needed.")
    return DriveAvailability("unavailable", tuple(reasons))


def inspect_model(model: Any, source_format: str = "MJCF") -> ModelSummary:
    """List the model's elements and make suggestions. `source_format` is "MJCF" or "URDF".

    Candidate wheel joints are hinge joints with an attached actuator (Requirement 11.2).
    A URDF compiles with no actuators, so for a URDF without actuators every hinge joint is
    a candidate that the actuator workflow can drive after confirmation (Requirement 33.4).
    """
    nu = int(model.nu)
    require_actuator = not (source_format == "URDF" and nu == 0)
    bodies = tuple(
        BodyInfo(
            _name(model, mujoco.mjtObj.mjOBJ_BODY, b, "body"),
            _name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.body_parentid[b]), "body")
            if int(model.body_parentid[b]) > 0
            else "world",
        )
        for b in range(1, int(model.nbody))
    )
    joints = tuple(
        JointInfo(
            _name(model, mujoco.mjtObj.mjOBJ_JOINT, j, "joint"),
            JOINT_TYPE_NAMES.get(int(model.jnt_type[j]), "unknown"),
            _name(model, mujoco.mjtObj.mjOBJ_BODY, int(model.jnt_bodyid[j]), "body"),
        )
        for j in range(int(model.njnt))
    )
    actuators = tuple(
        ActuatorInfo(
            _name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, a, "actuator"),
            mujoco.mjtTrn(int(model.actuator_trntype[a])).name.removeprefix("mjTRN_").lower(),
            _target_name(model, a),
        )
        for a in range(nu)
    )
    sensors = tuple(
        SensorInfo(_name(model, mujoco.mjtObj.mjOBJ_SENSOR, s, "sensor"), _sensor_type(model, s))
        for s in range(int(model.nsensor))
    )
    cands = _wheel_candidates(model, require_actuator)
    availability = _availability(source_format, cands, nu)
    profiles = ["passive"] + (["actuator_test"] if nu > 0 else [])
    notes = ["Wheel joints and base bodies are suggestions. NAVTRACE does not identify every wheel layout."]
    return ModelSummary(
        bodies=bodies,
        joints=joints,
        actuators=actuators,
        sensors=sensors,
        wheel_candidates=tuple(cands),
        suggested_pair=_suggest_pair(cands),
        base_body_candidates=tuple(_base_candidates(model)),
        differential_drive=availability,
        profiles_offered=tuple(profiles),
        notes=tuple(notes),
    )


def _target_name(model: Any, a: int) -> str:
    trn = int(model.actuator_trntype[a])
    tid = int(model.actuator_trnid[a][0])
    kinds = {
        int(mujoco.mjtTrn.mjTRN_JOINT): (mujoco.mjtObj.mjOBJ_JOINT, "joint"),
        int(mujoco.mjtTrn.mjTRN_JOINTINPARENT): (mujoco.mjtObj.mjOBJ_JOINT, "joint"),
        int(mujoco.mjtTrn.mjTRN_TENDON): (mujoco.mjtObj.mjOBJ_TENDON, "tendon"),
        int(mujoco.mjtTrn.mjTRN_SITE): (mujoco.mjtObj.mjOBJ_SITE, "site"),
        int(mujoco.mjtTrn.mjTRN_BODY): (mujoco.mjtObj.mjOBJ_BODY, "body"),
        int(mujoco.mjtTrn.mjTRN_SLIDERCRANK): (mujoco.mjtObj.mjOBJ_SITE, "site"),
    }
    if trn not in kinds or tid < 0:
        return ""
    return _name(model, kinds[trn][0], tid, kinds[trn][1])
