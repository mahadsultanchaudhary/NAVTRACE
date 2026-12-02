"""Batch 1B task 3.3: in-memory wheel actuator addition through MjSpec.

Spike code only. Workflow (Requirement 33), for developer-confirmed inputs:

1. validate the inputs (every field required; named-field errors),
2. load the model into an in-memory ``MjSpec`` (``fusestatic=False``, free joint on the
   base body added in memory for a URDF root link),
3. compile a probe model, then run the compatibility gate on it,
4. add two velocity actuators to the spec (never to a file), recompile,
5. write the derived MJCF string (``spec.to_xml()``) and report the mesh assets it needs.

The original file and the managed copy are only read. No imported content is executed.
Results are plain data; ``build_actuated_model`` never raises.

Nothing here claims general URDF support: it reports what happened for the files given.
"""
from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

SIG = mujoco.mjtState.mjSTATE_INTEGRATION
HINGE = int(mujoco.mjtJoint.mjJNT_HINGE)
JOINT_TYPE_NAMES = {
    int(mujoco.mjtJoint.mjJNT_FREE): "free",
    int(mujoco.mjtJoint.mjJNT_BALL): "ball",
    int(mujoco.mjtJoint.mjJNT_SLIDE): "slide",
    int(mujoco.mjtJoint.mjJNT_HINGE): "hinge",
}
LEFT_ACTUATOR_NAME = "navtrace_left_wheel_motor"
RIGHT_ACTUATOR_NAME = "navtrace_right_wheel_motor"
DEFAULT_KV = 0.2  # velocity-servo gain (N*m per rad/s). 2.0 (Batch 1A fixture) is unstable with Euler here
AXIS_LATERAL_MIN = 0.9  # |axis . base_y| needed for a wheel to be a lateral drive wheel


# --------------------------------------------------------------------------- inputs
@dataclass
class WheelInputs:
    """Developer-confirmed inputs (Requirement 33.4, 33.5). All fields are required."""

    left_joint: Any = None
    right_joint: Any = None
    wheel_radius_m: Any = None
    wheel_separation_m: Any = None
    ctrl_min: Any = None          # wheel angular velocity limit, rad/s
    ctrl_max: Any = None
    base_body: Any = None         # body whose Measured_Movement is used
    kv: float = DEFAULT_KV        # not part of the required set; a recorded default
    force_limit: float | None = None  # optional symmetric torque limit (N*m)


@dataclass
class FieldError:
    field: str
    message: str

    def __str__(self) -> str:
        return f"{self.field}: {self.message}"


def _is_number(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def validate_inputs(inp: WheelInputs) -> list[FieldError]:
    """Named-field errors for missing, wrongly typed or out-of-range values."""
    errs: list[FieldError] = []
    for name in ("left_joint", "right_joint", "base_body"):
        v = getattr(inp, name)
        if v is None or (isinstance(v, str) and not v.strip()):
            errs.append(FieldError(name, "is required"))
        elif not isinstance(v, str):
            errs.append(FieldError(name, "must be a name (text)"))
    for name in ("wheel_radius_m", "wheel_separation_m"):
        v = getattr(inp, name)
        if v is None:
            errs.append(FieldError(name, "is required"))
        elif not _is_number(v):
            errs.append(FieldError(name, "must be a finite number"))
        elif v <= 0:
            errs.append(FieldError(name, "must be greater than 0"))
    for name in ("ctrl_min", "ctrl_max"):
        v = getattr(inp, name)
        if v is None:
            errs.append(FieldError(name, "is required"))
        elif not _is_number(v):
            errs.append(FieldError(name, "must be a finite number"))
    if _is_number(inp.ctrl_min) and _is_number(inp.ctrl_max) and inp.ctrl_min >= inp.ctrl_max:
        errs.append(FieldError("ctrl_min", "must be less than ctrl_max"))
    if not _is_number(inp.kv) or inp.kv <= 0:
        errs.append(FieldError("kv", "must be a finite number greater than 0"))
    if inp.force_limit is not None and (not _is_number(inp.force_limit) or inp.force_limit <= 0):
        errs.append(FieldError("force_limit", "must be a finite number greater than 0 when given"))
    return errs


# --------------------------------------------------------------------------- results
@dataclass
class GateResult:
    """Compatibility gate for the Differential_Drive_Profile (design: Model Inspector)."""

    offered: bool
    reasons: list[str] = field(default_factory=list)


@dataclass
class BuildResult:
    ok: bool                              # actuated model compiled and gate passed
    start_enabled: bool                   # Start control (Requirement 33.7)
    profiles_offered: list[str]           # Requirement 33.9
    field_errors: list[FieldError] = field(default_factory=list)
    error: str | None = None              # readable text, with MuJoCo's text appended
    gate: GateResult | None = None
    actuators_added: bool = False
    native_actuators_used: bool = False
    model: Any = field(default=None, repr=False)
    spec: Any = field(default=None, repr=False)
    derived_xml: str | None = None
    asset_files: dict[str, bytes] = field(default_factory=dict, repr=False)
    metadata: dict | None = None
    drive: "DriveSetup | None" = None


@dataclass
class DriveSetup:
    left_act: int
    right_act: int
    left_sign: float
    right_sign: float
    radius: float
    separation: float


# --------------------------------------------------------------------------- helpers
def sha256_file(path: str | Path) -> str:
    return "sha256:" + hashlib.sha256(Path(path).read_bytes()).hexdigest()


def compile_spec(spec: Any, what: str = "model") -> tuple[Any, str | None]:
    """Compile; on failure return a readable message that keeps MuJoCo's own text."""
    try:
        return spec.compile(), None
    except Exception as exc:
        return None, f"The {what} could not be compiled. MuJoCo reported: {exc}"


def _joint_actuators(spec: Any) -> dict[str, list[Any]]:
    out: dict[str, list[Any]] = {}
    for a in spec.actuators:
        if int(a.trntype) == int(mujoco.mjtTrn.mjTRN_JOINT):
            out.setdefault(a.target, []).append(a)
    return out


def _is_velocity_actuator(a: Any) -> bool:
    kv = float(a.gainprm[0])
    return (int(a.gaintype) == int(mujoco.mjtGain.mjGAIN_FIXED)
            and int(a.biastype) == int(mujoco.mjtBias.mjBIAS_AFFINE)
            and kv > 0 and float(a.biasprm[2]) == -kv and float(a.biasprm[1]) == 0.0)


def collect_assets(spec: Any, model_dir: str | Path) -> tuple[dict[str, bytes], list[str]]:
    """Read the mesh files a derived MJCF string refers to, from the managed model dir.

    ``spec.to_xml()`` keeps ``meshdir`` and bare mesh file names, so the string only
    compiles when ``MjModel.from_xml_string(xml, assets=...)`` gets those bytes under
    their file names. Paths are confined to ``model_dir`` (never follows ``..``).
    """
    root = Path(model_dir).resolve()
    meshdir = spec.meshdir or ""
    assets: dict[str, bytes] = {}
    problems: list[str] = []
    for m in spec.meshes:
        if not m.file:
            continue
        p = (root / meshdir / m.file).resolve()
        if root != p and root not in p.parents:
            problems.append(f"mesh '{m.file}' resolves outside the model directory")
        elif not p.is_file():
            problems.append(f"mesh file '{m.file}' not found in the model directory")
        else:
            assets[m.file] = p.read_bytes()
    return assets, problems


def load_derived(xml: str, assets: dict[str, bytes]) -> tuple[Any, str | None]:
    try:
        return mujoco.MjModel.from_xml_string(xml, assets), None
    except Exception as exc:
        return None, f"The stored derived model could not be compiled. MuJoCo reported: {exc}"


def _joint_geometry(model: Any, data: Any, base_id: int, jid: int) -> tuple[np.ndarray, np.ndarray]:
    """Joint axis and joint anchor expressed in the base body frame (initial pose)."""
    r = data.xmat[base_id].reshape(3, 3)
    axis = r.T @ data.xaxis[jid]
    anchor = r.T @ (data.xanchor[jid] - data.xpos[base_id])
    return axis, anchor


def run_gate(model: Any, inp: WheelInputs, spec: Any) -> tuple[GateResult, dict]:
    """Differential-drive compatibility gate. Returns the result and drive facts.

    Offered only when: both joints exist as MuJoCo joints (a fixed URDF joint does not),
    are distinct, are hinge joints (URDF continuous/revolute), the base body exists,
    radius and separation are > 0 (checked in validate_inputs), the wheel axes are
    lateral (|axis.y| >= 0.9 in the base frame), the left wheel is on the base's +y side
    and the right wheel on -y (base +x is forward), and any native wheel actuators are
    velocity actuators on both wheels.
    """
    reasons: list[str] = []
    facts: dict = {}
    jids: dict[str, int] = {}
    for label, name in (("left_joint", inp.left_joint), ("right_joint", inp.right_joint)):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            reasons.append(
                f"{label} '{name}' does not exist in the compiled model (a URDF fixed joint "
                "or a joint that was fused away is not a MuJoCo joint)")
        else:
            jids[label] = jid
            t = int(model.jnt_type[jid])
            if t != HINGE:
                reasons.append(f"{label} '{name}' is a {JOINT_TYPE_NAMES[t]} joint; "
                               "a wheel must be a hinge (URDF continuous or revolute) joint")
    if inp.left_joint == inp.right_joint:
        reasons.append("left_joint and right_joint are the same joint")
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, inp.base_body)
    if base_id < 0:
        reasons.append(f"base_body '{inp.base_body}' does not exist in the compiled model")
    if reasons:
        return GateResult(False, reasons), facts

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    signs: dict[str, float] = {}
    for label, jid in jids.items():
        axis, anchor = _joint_geometry(model, data, base_id, jid)
        if abs(axis[1]) < AXIS_LATERAL_MIN:
            reasons.append(f"{label} axis is not lateral in the base frame (axis y-component "
                           f"{axis[1]:+.2f}); only wheels with axes along the base y axis are tested")
        signs[label] = 1.0 if axis[1] > 0 else -1.0
        facts[f"{label}_anchor_y"] = float(anchor[1])
    if not reasons:
        if facts["left_joint_anchor_y"] <= facts["right_joint_anchor_y"]:
            reasons.append("the confirmed left wheel is not on the +y side of the base "
                           "(base +x forward, +y left is assumed); left and right may be swapped")
    existing = _joint_actuators(spec)
    left_has = inp.left_joint in existing
    right_has = inp.right_joint in existing
    facts["native_left"], facts["native_right"] = left_has, right_has
    if left_has != right_has:
        reasons.append("only one of the two wheel joints already has an actuator; "
                       "NAVTRACE does not mix native and added actuators")
    elif left_has and right_has:
        for name in (inp.left_joint, inp.right_joint):
            if len(existing[name]) != 1 or not _is_velocity_actuator(existing[name][0]):
                reasons.append(f"existing actuator on '{name}' is not a single velocity actuator; "
                               "the differential-drive profile commands wheel velocities")
    facts["signs"] = signs
    return GateResult(not reasons, reasons), facts


def _actuator_index(model: Any, joint_name: str) -> int:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    for i in range(model.nu):
        if int(model.actuator_trntype[i]) == int(mujoco.mjtTrn.mjTRN_JOINT) \
                and int(model.actuator_trnid[i][0]) == jid:
            return i
    return -1


def _add_velocity_actuator(spec: Any, name: str, joint: str, inp: WheelInputs) -> None:
    kw: dict[str, Any] = dict(
        name=name, trntype=mujoco.mjtTrn.mjTRN_JOINT, target=joint,
        gaintype=mujoco.mjtGain.mjGAIN_FIXED, biastype=mujoco.mjtBias.mjBIAS_AFFINE,
        gainprm=[inp.kv] + [0.0] * 9, biasprm=[0.0, 0.0, -inp.kv] + [0.0] * 7,
        ctrllimited=1, ctrlrange=[inp.ctrl_min, inp.ctrl_max])
    if inp.force_limit is not None:
        kw.update(forcelimited=1, forcerange=[-inp.force_limit, inp.force_limit])
    spec.add_actuator(**kw)


def _kv_stability_problem(model: Any, inp: WheelInputs) -> str | None:
    """Explicit Euler treats the velocity-servo damping explicitly: kv*dt/inertia >= 1
    makes the wheel diverge (observed: NaN-level QACC within 16 ms at kv=2 for the
    fixture). Implicit integrators do not have this limit, so only Euler is checked."""
    if int(model.opt.integrator) != int(mujoco.mjtIntegrator.mjINT_EULER):
        return None
    for name in (inp.left_joint, inp.right_joint):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        dof = int(model.jnt_dofadr[jid])
        ratio = inp.kv * model.opt.timestep * float(model.dof_invweight0[dof])
        if ratio >= 1.0:
            return (f"{inp.kv} is too high for joint '{name}' with the Euler integrator "
                    f"(kv*timestep/inertia = {ratio:.2f}, must be below 1)")
    return None


def _prepare_base(spec: Any, base_body: str) -> str | None:
    """fusestatic off; add a free joint to the base if it has none (in memory only)."""
    spec.compiler.fusestatic = False
    body = spec.body(base_body)
    if body is None:
        return f"base_body '{base_body}' does not exist in the model"
    has_joint = body.first_joint() is not None
    if not has_joint and body.parent is not None and body.parent.name == "world":
        body.add_freejoint()
        return None
    return None


# --------------------------------------------------------------------------- main entry
def build_actuated_model(model_path: str | Path, inp: WheelInputs,
                         model_dir: str | Path | None = None,
                         add_floor: bool = False) -> BuildResult:
    """Run the Requirement 33 workflow for ``model_path``; never raises.

    ``model_dir`` is the managed model directory holding the mesh files (default: the
    model file's directory). ``add_floor`` adds a plane geom in memory (tests only).
    """
    model_path = Path(model_path)
    model_dir = Path(model_dir) if model_dir else model_path.parent

    errs = validate_inputs(inp)
    if errs:
        return BuildResult(False, False, ["passive"], field_errors=errs,
                           error="Invalid wheel settings: " + "; ".join(map(str, errs)))
    try:
        spec = mujoco.MjSpec.from_file(str(model_path))
    except Exception as exc:
        return BuildResult(False, False, [], error=f"The model could not be loaded. MuJoCo reported: {exc}")
    problem = _prepare_base(spec, inp.base_body)
    if problem:
        return BuildResult(False, False, ["passive"], error=problem,
                           gate=GateResult(False, [problem]))
    if add_floor:
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[5.0, 5.0, 0.1])
        spec.body(inp.base_body).pos = [0.0, 0.0, 0.002]

    probe, err = compile_spec(spec, "model")
    if probe is None:  # nothing was added yet: Start stays disabled, Passive only
        return BuildResult(False, False, ["passive"], error=err, spec=spec)

    gate, facts = run_gate(probe, inp, spec)
    if not gate.offered:
        # The unmodified model compiles, so a passive run remains possible.
        return BuildResult(False, True, ["passive"], gate=gate, spec=spec, model=probe,
                           error="Differential drive is withheld: " + "; ".join(gate.reasons))

    kv_problem = _kv_stability_problem(probe, inp) if not (facts["native_left"] and facts["native_right"]) else None
    if kv_problem:
        return BuildResult(False, True, ["passive"], gate=gate, spec=spec, model=probe,
                           field_errors=[FieldError("kv", kv_problem)],
                           error="Invalid wheel settings: kv: " + kv_problem)

    native = bool(facts["native_left"] and facts["native_right"])
    injected: list[dict] = []
    model = probe
    if not native:
        _add_velocity_actuator(spec, LEFT_ACTUATOR_NAME, inp.left_joint, inp)
        _add_velocity_actuator(spec, RIGHT_ACTUATOR_NAME, inp.right_joint, inp)
        model, err = compile_spec(spec, "model after adding wheel actuators")
        if model is None:
            return BuildResult(False, False, ["passive"], gate=gate, spec=spec, error=err,
                               actuators_added=True)
        for name, joint in ((LEFT_ACTUATOR_NAME, inp.left_joint), (RIGHT_ACTUATOR_NAME, inp.right_joint)):
            injected.append({
                "name": name, "type": "velocity", "target_joint": joint, "kv": inp.kv,
                "ctrlrange": [inp.ctrl_min, inp.ctrl_max],
                "forcerange": None if inp.force_limit is None else [-inp.force_limit, inp.force_limit]})

    xml = spec.to_xml()
    assets, asset_problems = collect_assets(spec, model_dir)
    if asset_problems:
        return BuildResult(False, False, ["passive"], gate=gate, spec=spec, model=model,
                           error="Derived model assets: " + "; ".join(asset_problems))
    drive = DriveSetup(
        left_act=_actuator_index(model, inp.left_joint),
        right_act=_actuator_index(model, inp.right_joint),
        left_sign=facts["signs"]["left_joint"], right_sign=facts["signs"]["right_joint"],
        radius=float(inp.wheel_radius_m), separation=float(inp.wheel_separation_m))
    limits = {"ctrl_min": inp.ctrl_min, "ctrl_max": inp.ctrl_max, "force_limit": inp.force_limit}
    metadata = {
        "derived_model": {
            "present": not native,
            "file": None,
            "injected_actuators": injected,
            "confirmed_left_joint": inp.left_joint,
            "confirmed_right_joint": inp.right_joint,
            "wheel_radius_m": float(inp.wheel_radius_m),
            "wheel_separation_m": float(inp.wheel_separation_m),
            "actuator_limits": limits,
            "base_body": inp.base_body,
            "native_actuators_used": native,
            "wheel_signs": {"left": drive.left_sign, "right": drive.right_sign},
            "in_memory_edits": ["compiler.fusestatic=False", "free joint on base body (if absent)"]
                               + (["plane geom (test only)"] if add_floor else []),
            "source_sha256": sha256_file(model_path),
            "asset_files": sorted(assets),
        }
    }
    return BuildResult(True, True, ["passive", "differential_drive"], gate=gate, actuators_added=not native,
                       native_actuators_used=native, model=model, spec=spec, derived_xml=xml,
                       asset_files=assets, metadata=metadata, drive=drive)


# --------------------------------------------------------------------------- driving
def wheel_ctrl(drive: DriveSetup, v: float, w: float, nu: int,
               lo: np.ndarray | None = None, hi: np.ndarray | None = None) -> np.ndarray:
    """Convert body linear (m/s) and angular (rad/s, +ccw) speed to wheel velocity ctrl."""
    half = drive.separation / 2.0
    ctrl = np.zeros(nu)
    ctrl[drive.left_act] = drive.left_sign * (v - w * half) / drive.radius
    ctrl[drive.right_act] = drive.right_sign * (v + w * half) / drive.radius
    if lo is not None and hi is not None:
        ctrl = np.clip(ctrl, lo, hi)
    return ctrl


def measure(data: Any, base_qpos_adr: int = 0, base_dof_adr: int = 0) -> np.ndarray:
    """time, x, y, z, yaw, vx, vy, vz, wz (world-frame), from qpos/qvel only."""
    q = data.qpos[base_qpos_adr:base_qpos_adr + 7]
    v = data.qvel[base_dof_adr:base_dof_adr + 6]
    w, x, y, z = q[3:7]
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.concatenate([[data.time], q[:3], [yaw], v[:3], [v[5]]])


MEASURE_COLUMNS = ["time", "x", "y", "z", "yaw", "vx", "vy", "vz", "wz"]


def run_scripted(model: Any, drive: DriveSetup, script: list[tuple[float, float, float]],
                 checkpoint_every: int | None = None) -> dict:
    """Run ``script`` = [(v, w, seconds), ...]. Returns measurements (row k = state k),
    ctrl (row k applied at state k) and optional integration-state checkpoints."""
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    lo, hi = model.actuator_ctrlrange[:, 0], model.actuator_ctrlrange[:, 1]
    meas = [measure(data)]
    ctrls: list[np.ndarray] = []
    cps: dict[int, np.ndarray] = {}
    step = 0
    n_state = mujoco.mj_stateSize(model, SIG)

    def snap() -> None:
        s = np.empty(n_state)
        mujoco.mj_getState(model, data, s, SIG)
        cps[step] = s

    if checkpoint_every:
        snap()
    for v, w, seconds in script:
        for _ in range(int(round(seconds / model.opt.timestep))):
            c = wheel_ctrl(drive, v, w, model.nu, lo, hi)
            data.ctrl[:] = c
            ctrls.append(c)
            mujoco.mj_step(model, data)
            step += 1
            meas.append(measure(data))
            if checkpoint_every and step % checkpoint_every == 0:
                snap()
    return {"measurements": np.array(meas), "ctrl": np.array(ctrls), "checkpoints": cps}


def replay_from_checkpoint(model: Any, checkpoint: np.ndarray, start_step: int,
                           ctrl: np.ndarray) -> np.ndarray:
    """Restore ``checkpoint`` (state at ``start_step``) and step the recorded controls
    (row k applied at state k). Returns measurement rows for states start_step..end."""
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_setState(model, data, checkpoint, SIG)
    mujoco.mj_forward(model, data)
    rows = [measure(data)]
    for k in range(start_step, len(ctrl)):
        data.ctrl[:] = ctrl[k]
        mujoco.mj_step(model, data)
        rows.append(measure(data))
    return np.array(rows)


# Approved Replay_Tolerances (position m, angle rad, velocity, time s) per measure column.
TOLERANCES = {"time": 1e-9, "x": 1e-6, "y": 1e-6, "z": 1e-6, "yaw": 1e-6,
              "vx": 1e-5, "vy": 1e-5, "vz": 1e-5, "wz": 1e-5}


def compare_measurements(a: np.ndarray, b: np.ndarray) -> dict[str, float]:
    """Max abs difference per column (yaw by wrapped difference)."""
    d = np.abs(a - b)
    yaw = MEASURE_COLUMNS.index("yaw")
    d[:, yaw] = np.abs((a[:, yaw] - b[:, yaw] + np.pi) % (2 * np.pi) - np.pi)
    return {c: float(d[:, i].max()) for i, c in enumerate(MEASURE_COLUMNS)}


def within_tolerances(diffs: dict[str, float]) -> bool:
    return all(diffs[c] <= TOLERANCES[c] for c in MEASURE_COLUMNS)
