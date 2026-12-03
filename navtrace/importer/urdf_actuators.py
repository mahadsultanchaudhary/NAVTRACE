"""URDF wheel-actuator workflow (Requirement 33, decisions D1 and D5).

MuJoCo imports no URDF transmissions, so a URDF compiles with no actuators. After the
developer confirms the left and right wheel joints and supplies the wheel radius, wheel
separation and actuator limits, this module adds two velocity actuators to an IN-MEMORY
`MjSpec`, recompiles, validates, and writes the derived MJCF as a SEPARATE file. The
original URDF and the managed copy are only read, never modified.

Supported subset, stated plainly: two driven wheels about the base y axis. Batch 1B showed
this for one fixture and its variants only. NAVTRACE does not claim arbitrary URDF or mesh
compatibility. The Differential_Drive_Profile is offered only when the compatibility gate
passes; otherwise only the Passive_Profile is offered, with the reasons.

D5: the Euler integrator is kept, the default `kv` is 0.2, and any `kv` where
`kv * dt / wheel_inertia` is 1 or more is rejected. "wheel_inertia" is MuJoCo's effective
joint inertia for the wheel degree of freedom, 1 / dof_invweight0 (the same measure the
spike used when it observed kv=2 diverge). This is basic validation of one failure mode,
not a stability guarantee.

Results are data (`ImportIssue`: code, reason, field, path), never raised exceptions.
Imported files are read as data and handed to MuJoCo; nothing in them is run.
"""

from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import mujoco

from navtrace.importer.compile import CompileIssue, compile_model, compile_spec, internal_error, translate_error
from navtrace.importer.inspector import (
    AXIS_LATERAL_MIN,
    HINGE,
    JOINT_TYPE_NAMES,
    joint_frame_in_body,
)
from navtrace.importer.issues import ImportIssue

SUPPORTED_SUBSET = "two driven wheels about the base y axis"
DEFAULT_KV = 0.2
LEFT_ACTUATOR_NAME = "navtrace_left_wheel_motor"
RIGHT_ACTUATOR_NAME = "navtrace_right_wheel_motor"
DERIVED_FILE_NAME = "derived.mjcf.xml"
PROFILE_PASSIVE = "passive"
PROFILE_DIFF_DRIVE = "differential_drive"


# --------------------------------------------------------------------------- inputs
@dataclass
class WheelInputs:
    """Developer-confirmed inputs (Requirements 33.4, 33.5). Every required field must be set."""

    left_joint: Any = None
    right_joint: Any = None
    wheel_radius_m: Any = None
    wheel_separation_m: Any = None
    ctrl_min: Any = None  # wheel angular velocity limit, rad/s
    ctrl_max: Any = None
    base_body: Any = None  # body whose Measured_Movement is used
    kv: Any = DEFAULT_KV  # velocity-servo gain; default 0.2 (D5)
    force_limit: Any = None  # optional symmetric torque limit, N*m


def _is_number(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _issue(code: str, reason: str, fld: str, path: str, detail: str | None = None) -> ImportIssue:
    return ImportIssue(code, reason, fld, path, detail)


FIELD_LABELS = {
    "left_joint": "left wheel joint", "right_joint": "right wheel joint", "base_body": "base body",
    "wheel_radius_m": "wheel radius", "wheel_separation_m": "wheel separation",
    "ctrl_min": "lower wheel velocity limit", "ctrl_max": "upper wheel velocity limit",
    "kv": "velocity gain (kv)", "force_limit": "torque limit",
}


def field_label(fld: str) -> str:
    """Readable name of an input field. The field name itself stays in `ImportIssue.field` for the UI."""
    return FIELD_LABELS.get(fld, fld)


def _cap(text: str) -> str:
    return text[:1].upper() + text[1:]


def validate_inputs(inp: WheelInputs, path: str = "") -> list[ImportIssue]:
    """Named-field issues for missing, wrongly typed or out-of-range values. Reasons are readable."""
    out: list[ImportIssue] = []
    for name in ("left_joint", "right_joint", "base_body"):
        v = getattr(inp, name)
        if v is None or (isinstance(v, str) and not v.strip()):
            out.append(_issue("field_required", f"Choose the {field_label(name)}. Confirm it before wheel actuators are added.", name, path))
        elif not isinstance(v, str):
            out.append(_issue("field_invalid", f"The {field_label(name)} must be a name (text).", name, path))
    for name in ("wheel_radius_m", "wheel_separation_m"):
        v = getattr(inp, name)
        if v is None:
            out.append(_issue("field_required", f"Enter the {field_label(name)} in metres.", name, path))
        elif not _is_number(v):
            out.append(_issue("field_invalid", f"The {field_label(name)} must be a number.", name, path))
        elif v <= 0:
            out.append(_issue("field_invalid", f"{_cap(field_label(name))} must be greater than 0.", name, path))
    for name in ("ctrl_min", "ctrl_max"):
        v = getattr(inp, name)
        if v is None:
            out.append(_issue("field_required", f"Enter the {field_label(name)} in rad/s.", name, path))
        elif not _is_number(v):
            out.append(_issue("field_invalid", f"The {field_label(name)} must be a number.", name, path))
    if _is_number(inp.ctrl_min) and _is_number(inp.ctrl_max) and inp.ctrl_min >= inp.ctrl_max:
        out.append(_issue("field_invalid", "The lower wheel velocity limit must be less than the upper limit.", "ctrl_min", path))
    if not _is_number(inp.kv) or inp.kv <= 0:
        out.append(_issue("field_invalid", "The velocity gain (kv) must be a number greater than 0.", "kv", path))
    if inp.force_limit is not None and (not _is_number(inp.force_limit) or inp.force_limit <= 0):
        out.append(_issue("field_invalid", "The torque limit must be a number greater than 0 when given.", "force_limit", path))
    return out


# --------------------------------------------------------------------------- results
@dataclass
class GateResult:
    """Compatibility gate for the Differential_Drive_Profile."""

    offered: bool
    reasons: list[ImportIssue] = field(default_factory=list)

    @property
    def messages(self) -> list[str]:
        return [r.reason for r in self.reasons]


@dataclass(frozen=True)
class DriveSetup:
    """Facts the Differential_Drive_Profile needs. Signs come from each wheel axis."""

    left_actuator: int
    right_actuator: int
    left_sign: float
    right_sign: float
    radius_m: float
    separation_m: float


@dataclass
class ActuatorBuildResult:
    ok: bool  # actuated model compiled, derived model matches, gate passed
    start_enabled: bool  # Start control (Requirement 33.7)
    profiles_offered: list[str]  # Requirement 33.9
    issues: list[ImportIssue] = field(default_factory=list)
    error: str | None = None  # readable summary
    compile_issue: CompileIssue | None = None
    gate: GateResult | None = None
    actuators_added: bool = False
    native_actuators_used: bool = False
    model: Any = field(default=None, repr=False)
    spec: Any = field(default=None, repr=False)
    derived_xml: str | None = None
    meshdir: str = ""
    asset_files: dict[str, bytes] = field(default_factory=dict, repr=False)
    metadata: dict[str, Any] | None = None
    drive: DriveSetup | None = None
    source_path: Path | None = None


@dataclass
class DerivedFiles:
    ok: bool
    path: Path | None = None
    files: list[str] = field(default_factory=list)  # relative to the output directory
    sha256: str | None = None
    issues: list[ImportIssue] = field(default_factory=list)


# --------------------------------------------------------------------------- helpers
def sha256_file(path: str | Path) -> str:
    return "sha256:" + hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _joint_actuators(spec: Any) -> dict[str, list[Any]]:
    out: dict[str, list[Any]] = {}
    for a in spec.actuators:
        if int(a.trntype) == int(mujoco.mjtTrn.mjTRN_JOINT):
            out.setdefault(a.target, []).append(a)
    return out


def _is_velocity_actuator(a: Any) -> bool:
    kv = float(a.gainprm[0])
    return (
        int(a.gaintype) == int(mujoco.mjtGain.mjGAIN_FIXED)
        and int(a.biastype) == int(mujoco.mjtBias.mjBIAS_AFFINE)
        and kv > 0
        and float(a.biasprm[2]) == -kv
        and float(a.biasprm[1]) == 0.0
    )


def collect_assets(spec: Any, model_dir: str | Path) -> tuple[dict[str, bytes], list[str]]:
    """Read the mesh files a derived MJCF string refers to, from the managed model directory.

    `spec.to_xml()` keeps `meshdir` and bare mesh file names, so the string only compiles when
    `MjModel.from_xml_string(xml, assets)` gets those bytes under their file names. Each path is
    confined to `model_dir` (a mesh resolving outside, or missing, is a problem, not a read).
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


def load_derived(xml: str, assets: dict[str, bytes], file: str = DERIVED_FILE_NAME) -> tuple[Any, CompileIssue | None]:
    """Compile a derived MJCF string with its mesh bytes."""
    try:
        return mujoco.MjModel.from_xml_string(xml, assets), None
    except Exception as exc:
        return None, translate_error(exc, file, "stored derived model")


def run_gate(model: Any, inp: WheelInputs, spec: Any, path: str = "", is_urdf: bool = True) -> tuple[GateResult, dict[str, Any]]:
    """Differential-drive compatibility gate on a compiled probe model.

    Offered only when: both joints exist as MuJoCo joints (a URDF fixed joint does not), are
    distinct, are hinge joints, the base body exists, the wheel axes are lateral
    (|axis.y| >= 0.9 in the base frame), the left wheel is on the base's +y side and the right
    on -y (base +x is forward), and any native wheel actuators are single velocity actuators on
    both wheels. Actuators are only ever added to a URDF.
    """
    reasons: list[ImportIssue] = []
    facts: dict[str, Any] = {}
    jids: dict[str, int] = {}
    for fld, name in (("left_joint", inp.left_joint), ("right_joint", inp.right_joint)):
        if not isinstance(name, str) or not name.strip():
            continue  # a missing or wrongly typed name is reported by validate_inputs
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0:
            reasons.append(_issue(
                "gate_joint_missing",
                f"The {field_label(fld)} '{name}' does not exist in the compiled model (a URDF fixed joint or a joint "
                "that was fused away is not a MuJoCo joint).", fld, path))
        else:
            jids[fld] = jid
            t = int(model.jnt_type[jid])
            if t != HINGE:
                reasons.append(_issue(
                    "gate_joint_not_hinge",
                    f"The {field_label(fld)} '{name}' is a {JOINT_TYPE_NAMES.get(t, 'unknown')} joint; a wheel must be a hinge "
                    "(URDF continuous or revolute) joint.", fld, path))
    if isinstance(inp.left_joint, str) and inp.left_joint.strip() and inp.left_joint == inp.right_joint:
        reasons.append(_issue(
            "gate_same_joint", "The left and right wheel joints are the same joint; choose two different wheels.",
            "right_joint", path))
    base_id = -1
    if isinstance(inp.base_body, str) and inp.base_body.strip():
        base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, inp.base_body)
        if base_id < 0:
            reasons.append(_issue(
                "gate_base_missing", f"The base body '{inp.base_body}' does not exist in the compiled model.", "base_body", path))
    if reasons or len(jids) < 2 or base_id < 0:
        return GateResult(False, reasons), facts

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    signs: dict[str, float] = {}
    anchors: dict[str, float] = {}
    for fld, jid in jids.items():
        axis, anchor = joint_frame_in_body(model, data, base_id, jid)
        if abs(axis[1]) < AXIS_LATERAL_MIN:
            reasons.append(_issue(
                "gate_axis_not_lateral",
                f"The {field_label(fld)} axis is not lateral in the base frame (axis y-component {axis[1]:+.2f}). "
                f"Only {SUPPORTED_SUBSET} is supported.", fld, path))
        signs[fld] = 1.0 if axis[1] > 0 else -1.0
        anchors[fld] = float(anchor[1])
    if not reasons and anchors["left_joint"] <= anchors["right_joint"]:
        reasons.append(_issue(
            "gate_sides_swapped",
            "The confirmed left wheel is not on the +y side of the base (base +x forward and +y left are "
            "assumed). Left and right may be swapped.", "left_joint", path))
    existing = _joint_actuators(spec)
    left_has, right_has = inp.left_joint in existing, inp.right_joint in existing
    facts["native_left"], facts["native_right"] = left_has, right_has
    if left_has != right_has:
        reasons.append(_issue(
            "gate_mixed_actuators",
            "Only one of the two wheel joints already has an actuator. NAVTRACE does not mix native and added actuators.",
            "left_joint", path))
    elif left_has and right_has:
        for fld, name in (("left_joint", inp.left_joint), ("right_joint", inp.right_joint)):
            if len(existing[name]) != 1 or not _is_velocity_actuator(existing[name][0]):
                reasons.append(_issue(
                    "gate_native_not_velocity",
                    f"The existing actuator on '{name}' is not a single velocity actuator; the "
                    "differential-drive profile commands wheel velocities.", fld, path))
    elif not is_urdf:
        driven = sorted(existing)
        if driven:
            why = (f"The confirmed wheel joints '{inp.left_joint}' and '{inp.right_joint}' have no actuators in this "
                   f"MJCF model. Its actuators drive: {', '.join(driven)}. Confirm the joints those actuators "
                   "drive, or add wheel actuators for the confirmed joints to the MJCF file.")
        else:
            why = (f"The confirmed wheel joints '{inp.left_joint}' and '{inp.right_joint}' have no actuators: this MJCF "
                   "model has no joint actuators. NAVTRACE adds wheel actuators to URDF models only, so add them to "
                   "the MJCF file.")
        reasons.append(_issue("gate_not_urdf", why, "left_joint", path))
    facts["signs"] = signs
    return GateResult(not reasons, reasons), facts


def kv_stability_problem(model: Any, inp: WheelInputs, path: str = "") -> ImportIssue | None:
    """Reject `kv * dt / wheel_inertia` of 1 or more under Euler (decision D5).

    Explicit Euler treats the velocity-servo damping explicitly, so the wheel diverges when the
    ratio reaches 1. wheel_inertia is 1 / dof_invweight0 of the wheel's degree of freedom.
    """
    if int(model.opt.integrator) != int(mujoco.mjtIntegrator.mjINT_EULER):
        return _issue(
            "integrator_not_euler",
            "URDF-derived models keep the Euler integrator, but this model uses another integrator.",
            "integrator", path)
    for fld, name in (("left_joint", inp.left_joint), ("right_joint", inp.right_joint)):
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        dof = int(model.jnt_dofadr[jid])
        inertia = 1.0 / float(model.dof_invweight0[dof]) if float(model.dof_invweight0[dof]) > 0 else math.inf
        ratio = inp.kv * float(model.opt.timestep) / inertia
        if ratio >= 1.0:
            return _issue(
                "kv_unstable",
                f"kv {inp.kv} is too high for '{name}' with the Euler integrator: kv * dt / wheel_inertia = "
                f"{ratio:.2f}, and it must be below 1. Lower kv (the default is {DEFAULT_KV}).",
                "kv", path, f"timestep={float(model.opt.timestep)}; wheel_inertia={inertia:.6g}; ratio={ratio:.6g}")
    return None


def kv_ratio(model: Any, joint_name: str, kv: float) -> float:
    """kv * dt / wheel_inertia for one wheel joint (for reports and tests)."""
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    dof = int(model.jnt_dofadr[jid])
    return kv * float(model.opt.timestep) * float(model.dof_invweight0[dof])


def _prepare_base(spec: Any, base_body: str) -> None:
    """In memory only: keep static bodies and give a world-attached base a free joint if it has none."""
    spec.compiler.fusestatic = False
    body = spec.body(base_body)
    if body is not None and body.first_joint() is None and body.parent is not None and body.parent.name == "world":
        body.add_freejoint()


def _actuator_index(model: Any, joint_name: str) -> int:
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    for i in range(int(model.nu)):
        if int(model.actuator_trntype[i]) == int(mujoco.mjtTrn.mjTRN_JOINT) and int(model.actuator_trnid[i][0]) == jid:
            return i
    return -1


def _add_velocity_actuator(spec: Any, name: str, joint: str, inp: WheelInputs) -> None:
    kw: dict[str, Any] = dict(
        name=name,
        trntype=mujoco.mjtTrn.mjTRN_JOINT,
        target=joint,
        gaintype=mujoco.mjtGain.mjGAIN_FIXED,
        biastype=mujoco.mjtBias.mjBIAS_AFFINE,
        gainprm=[inp.kv] + [0.0] * 9,
        biasprm=[0.0, 0.0, -inp.kv] + [0.0] * 7,
        ctrllimited=1,
        ctrlrange=[inp.ctrl_min, inp.ctrl_max],
    )
    if inp.force_limit is not None:
        kw.update(forcelimited=1, forcerange=[-inp.force_limit, inp.force_limit])
    spec.add_actuator(**kw)


def _passive_only(error: str, issues: list[ImportIssue], *, start_enabled: bool, **kw: Any) -> ActuatorBuildResult:
    return ActuatorBuildResult(False, start_enabled, [PROFILE_PASSIVE], issues=issues, error=error, **kw)


# --------------------------------------------------------------------------- main entry
def build_actuated_model(model_path: str | Path, inp: WheelInputs, model_dir: str | Path | None = None) -> ActuatorBuildResult:
    """Run the Requirement 33 workflow for the MANAGED copy at `model_path`. Never raises.

    `model_dir` is the managed model directory that holds the mesh files (default: the model
    file's directory). Nothing is written. The file is checked by SHA-256 before and after, and
    the result is failed if it changed.
    """
    path = Path(model_path)
    label = path.name
    mdir = Path(model_dir) if model_dir else path.parent
    try:
        before = sha256_file(path)
    except OSError as exc:
        return ActuatorBuildResult(
            False, False, [], error=f"The model file '{label}' could not be read.",
            issues=[_issue("file_unreadable", f"The model file '{label}' could not be read.", "model", label, str(exc))])
    try:
        result = _build(path, label, mdir, inp)
    except Exception as exc:  # internal error: readable summary, trace secondary
        ci = internal_error(exc, label, "model")
        return ActuatorBuildResult(
            False, False, [PROFILE_PASSIVE], error=ci.reason, compile_issue=ci,
            issues=[ci.to_import_issue()])
    result.source_path = path
    try:
        after = sha256_file(path)
    except OSError:
        after = None
    if after != before:
        return ActuatorBuildResult(
            False, False, [],
            error=f"The model file '{label}' changed while wheel actuators were added. NAVTRACE never modifies model files.",
            issues=[_issue("source_modified", f"The model file '{label}' changed during the workflow.", "model", label)])
    return result


def _build(path: Path, label: str, mdir: Path, inp: WheelInputs) -> ActuatorBuildResult:
    errs = validate_inputs(inp, label)
    is_urdf = path.suffix.lower() == ".urdf"
    try:
        spec = mujoco.MjSpec.from_file(str(path))
    except Exception as exc:
        ci = translate_error(exc, label)
        return ActuatorBuildResult(False, False, [], error=ci.reason, compile_issue=ci, issues=[ci.to_import_issue()])
    if isinstance(inp.base_body, str) and inp.base_body.strip():
        _prepare_base(spec, inp.base_body)

    probe, ci = compile_spec(spec, label)
    if probe is None:  # nothing added yet: Start stays disabled, Passive only
        assert ci is not None
        return _passive_only(ci.reason, errs + [ci.to_import_issue()], start_enabled=False, compile_issue=ci, spec=spec)

    gate, facts = run_gate(probe, inp, spec, label, is_urdf)
    if errs:  # report every problem in one pass: input checks first, then the gate's reasons
        issues = errs + [r for r in gate.reasons if (r.code, r.field) not in {(e.code, e.field) for e in errs}]
        return _passive_only("; ".join(i.reason for i in issues), issues, start_enabled=False, gate=gate, spec=spec, model=probe)
    if not gate.offered:
        # The unmodified model compiled, so a passive run remains possible (Requirement 33.9).
        return _passive_only(
            "Differential drive is withheld: " + "; ".join(gate.messages), list(gate.reasons),
            start_enabled=True, gate=gate, spec=spec, model=probe)

    native = bool(facts["native_left"] and facts["native_right"])
    ratio: float | None = None
    if not native:
        problem = kv_stability_problem(probe, inp, label)
        if problem is not None:
            return _passive_only(
                f"Invalid wheel settings: {problem.field}: {problem.reason}", [problem],
                start_enabled=True, gate=gate, spec=spec, model=probe)
        ratio = max(kv_ratio(probe, inp.left_joint, inp.kv), kv_ratio(probe, inp.right_joint, inp.kv))

    injected: list[dict[str, Any]] = []
    model = probe
    if not native:
        _add_velocity_actuator(spec, LEFT_ACTUATOR_NAME, inp.left_joint, inp)
        _add_velocity_actuator(spec, RIGHT_ACTUATOR_NAME, inp.right_joint, inp)
        model, ci = compile_spec(spec, label, "model after adding wheel actuators")
        if model is None:
            assert ci is not None
            return _passive_only(ci.reason, [ci.to_import_issue()], start_enabled=False, compile_issue=ci,
                                 gate=gate, spec=spec, actuators_added=True)
        for name, joint in ((LEFT_ACTUATOR_NAME, inp.left_joint), (RIGHT_ACTUATOR_NAME, inp.right_joint)):
            injected.append({
                "name": name, "type": "velocity", "target_joint": joint, "kv": inp.kv,
                "ctrlrange": [inp.ctrl_min, inp.ctrl_max],
                "forcerange": None if inp.force_limit is None else [-inp.force_limit, inp.force_limit],
            })

    xml = spec.to_xml()
    assets, problems = collect_assets(spec, mdir)
    if problems:
        issues = [_issue("derived_asset_problem", p.capitalize() + ".", "mesh", label) for p in problems]
        return _passive_only("The derived model's mesh files have a problem: " + "; ".join(problems), issues,
                             start_enabled=False, gate=gate, spec=spec, model=model)
    derived, dci = load_derived(xml, assets)
    if derived is None or not _same_shape(derived, model):
        reason = dci.reason if dci else "The derived model does not match the model that was just compiled."
        issue = dci.to_import_issue() if dci else _issue("derived_mismatch", reason, "derived_model", label)
        return _passive_only(reason, [issue], start_enabled=False, compile_issue=dci, gate=gate, spec=spec, model=model)

    drive = DriveSetup(
        left_actuator=_actuator_index(model, inp.left_joint),
        right_actuator=_actuator_index(model, inp.right_joint),
        left_sign=facts["signs"]["left_joint"],
        right_sign=facts["signs"]["right_joint"],
        radius_m=float(inp.wheel_radius_m),
        separation_m=float(inp.wheel_separation_m),
    )
    metadata = {
        "derived_model": {
            "present": not native,
            "file": None,  # set by write_derived or the Project store
            "sha256": None,
            "injected_actuators": injected,
            "confirmed_left_joint": inp.left_joint,
            "confirmed_right_joint": inp.right_joint,
            "wheel_radius_m": float(inp.wheel_radius_m),
            "wheel_separation_m": float(inp.wheel_separation_m),
            "actuator_limits": {"ctrl_min": inp.ctrl_min, "ctrl_max": inp.ctrl_max, "force_limit": inp.force_limit},
            "base_body": inp.base_body,
            "native_actuators_used": native,
            "wheel_signs": {"left": drive.left_sign, "right": drive.right_sign},
            "integrator": "euler",
            "kv": inp.kv if not native else None,
            "kv_stability_ratio": ratio,
            "in_memory_edits": ["compiler.fusestatic=False", "free joint on base body (if absent)"],
            "source_sha256": sha256_file(path),
            "asset_files": sorted(assets),
            "supported_subset": SUPPORTED_SUBSET,
        }
    }
    return ActuatorBuildResult(
        True, True, [PROFILE_PASSIVE, PROFILE_DIFF_DRIVE], gate=gate, actuators_added=not native,
        native_actuators_used=native, model=model, spec=spec, derived_xml=xml, meshdir=spec.meshdir or "",
        asset_files=assets, metadata=metadata, drive=drive)


def _same_shape(a: Any, b: Any) -> bool:
    return all(int(getattr(a, k)) == int(getattr(b, k)) for k in ("nq", "nv", "nu", "nbody", "njnt", "ngeom", "nmesh"))


# --------------------------------------------------------------------------- storing the derived model
def write_derived(result: ActuatorBuildResult, out_dir: str | Path, name: str = DERIVED_FILE_NAME) -> DerivedFiles:
    """Write the derived MJCF and its mesh files to `out_dir`, a directory separate from the source.

    The mesh files go where the derived XML's `meshdir` expects them, so the stored model compiles
    by itself. Refuses to write into the source file's directory, refuses to overwrite an existing
    file, and recompiles the stored file to confirm it matches. Never touches the source.
    """
    fail = lambda code, reason, f="derived_model": DerivedFiles(False, issues=[_issue(code, reason, f, str(out_dir))])  # noqa: E731
    if not result.ok or result.derived_xml is None or result.metadata is None:
        return fail("derived_not_available", "There is no validated derived model to store.")
    out = Path(out_dir)
    src_dir = result.source_path.parent.resolve() if result.source_path else None
    if src_dir is not None and out.resolve() == src_dir:
        return fail("derived_dir_is_source", "The derived model must be stored apart from the model it came from.", "out_dir")
    target = out / name
    if Path(name).name != name or not name.endswith(".xml"):
        return fail("derived_name_invalid", "The derived file name must be a plain .xml file name.", "name")
    writes: dict[Path, bytes] = {target: result.derived_xml.encode("utf-8")}
    root = out.resolve()
    for key, data in result.asset_files.items():
        dest = (root / result.meshdir / key).resolve()
        if root not in dest.parents:
            return fail("derived_asset_escapes", f"The mesh '{key}' would be stored outside the derived model folder.", "mesh")
        writes[dest] = data
    for p in writes:
        if p.exists():
            return fail("derived_exists", f"'{p.name}' already exists; NAVTRACE does not overwrite files.", "out_dir")
    for p, data in writes.items():
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(data)
    check = compile_model(target)
    if not check.ok or result.model is None or not _same_shape(check.model, result.model):
        reason = check.issue.reason if check.issue else "The stored derived model does not match the validated model."
        return DerivedFiles(False, target, issues=[_issue("derived_recompile_failed", reason, "derived_model", str(target))])
    rels = sorted(str(p.relative_to(root)) for p in writes)
    digest = sha256_file(target)
    dm = result.metadata["derived_model"]
    dm["file"], dm["sha256"], dm["stored_files"] = name, digest, rels
    return DerivedFiles(True, target, rels, digest)
