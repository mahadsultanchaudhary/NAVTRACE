"""Task 1.11: measure replay drift for the Batch 1A report (BATCH1A_NOTES.md).

Run:  .venv/bin/python -m spikes.batch1a.measure_drift
Uses only the existing spike modules (record, save, restore, replay, compare,
no_warmstart); changes none of them. Writes recordings under .tmp/drift_<scenario>/ and
a results file spikes/batch1a/drift_results.json. Informational: it never asserts.
"""
from __future__ import annotations

import json
import os
import platform
import shutil
import time
from pathlib import Path

import mujoco
import numpy as np

from spikes.batch1a.compare import compare
from spikes.batch1a.no_warmstart import replay_without_warmstart
from spikes.batch1a.replay import replay_in_fresh_process
from spikes.batch1a.restore import CheckpointSelection, select_replay_start
from spikes.batch1a.run_sim import load_model
from spikes.batch1a.save import load, measure, record, save

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT / ".tmp"
DT = 0.002


def steps(seconds: float) -> int:
    return round(seconds / DT)


def script_forward(n: int) -> np.ndarray:
    return np.full((n, 2), 20.0)


def script_contact_heavy(n: int, seed: int) -> np.ndarray:
    """6 s straight at the wall, then seeded piecewise-constant segments of 0.3-2 s.
    Each segment: left/right wheel targets drawn from {-20,-10,0,10,20}. Gives stops,
    starts, reversals and turns, so the base presses on and slides along the wall."""
    rng = np.random.default_rng(seed)
    c = np.zeros((n, 2))
    c[:steps(6.0)] = 20.0
    i = steps(6.0)
    while i < n:
        j = min(n, i + steps(float(rng.uniform(0.3, 2.0))))
        c[i:j] = rng.choice([-20.0, -10.0, 0.0, 10.0, 20.0], size=2)
        i = j
    return c


def contact_profile(ctrl: np.ndarray) -> dict:
    """Separate pass (same controls) describing how contact-heavy the scenario is."""
    m = load_model()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    wall = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "wall")
    f6 = np.zeros(6)
    n_contact = n_wall = 0
    max_ncon = 0
    max_force = 0.0
    wall_to_slide = 0
    for i in range(len(ctrl)):
        d.ctrl[:] = ctrl[i]
        mujoco.mj_step(m, d)
        if d.ncon:
            n_contact += 1
            max_ncon = max(max_ncon, d.ncon)
        hit = False
        for k in range(d.ncon):
            c = d.contact[k]
            if wall in (c.geom1, c.geom2):
                hit = True
                mujoco.mj_contactForce(m, d, k, f6)
                max_force = max(max_force, float(f6[0]))
                wall_to_slide += int(np.hypot(*f6[1:3]) > 1e-3)
        n_wall += int(hit)
    return {"steps_with_any_contact": n_contact, "steps_with_wall_contact": n_wall,
            "max_ncon": max_ncon, "max_wall_normal_force_N": max_force,
            "wall_contact_steps_with_friction_force": wall_to_slide,
            "wall_contact_s": n_wall * DT}


def summarise(cmp) -> dict:
    return {"status": cmp.status, "compared_steps": list(cmp.compared_steps or []),
            "worst_max_abs": max(s.max_abs_diff for s in cmp.signals) if cmp.signals else None,
            "worst_rms": max(s.rms_diff for s in cmp.signals) if cmp.signals else None,
            "exceeding": cmp.exceeding,
            "signals": {s.name: {"max_abs": s.max_abs_diff, "rms": s.rms_diff,
                                 "first_beyond": s.first_step_beyond_tolerance,
                                 "tol": s.tolerance} for s in cmp.signals}}


def selection_at(meta: dict, step: int, trigger: int) -> CheckpointSelection:
    c = next(c for c in meta["checkpoints"] if c["step"] == step)
    return CheckpointSelection(c["array"], c["step"], c["sim_time"], trigger, 20.0, False)


def bitwise_equal_rows(orig: np.ndarray, rep) -> dict:
    lo = int(rep.step_index[0])
    o = orig[lo:lo + len(rep.step_index)]
    eq = np.all(o == rep.measurements, axis=1)
    return {"rows": int(len(eq)), "rows_bitwise_equal": int(eq.sum())}


def physics_only_in_process(meta, arrays, sel, model) -> dict:
    """mjSTATE_PHYSICS (qpos, qvel, act; NO time, NO warmstart) restore, in this process,
    then replay recorded ctrl. Time restarts at 0, so sim_time is expected to differ."""
    sig = mujoco.mjtState.mjSTATE_PHYSICS
    full = mujoco.mjtState.mjSTATE_INTEGRATION
    scratch = mujoco.MjData(model)
    mujoco.mj_setState(model, scratch, arrays[sel.array], full)
    phys = np.empty(mujoco.mj_stateSize(model, sig))
    mujoco.mj_getState(model, scratch, phys, sig)
    d = mujoco.MjData(model)
    mujoco.mj_resetData(model, d)
    mujoco.mj_setState(model, d, phys, sig)
    mujoco.mj_forward(model, d)
    out = [measure(d)]
    for k in range(sel.step, meta["n_steps"]):
        d.ctrl[:] = arrays["ctrl"][k]
        mujoco.mj_step(model, d)
        out.append(measure(d))
    out = np.array(out)
    ref = arrays["measurements"][sel.step:]
    diff = np.abs(out - ref)
    cols = meta["recording_arrays"]["measurement_columns"]
    return {"time_after_restore": float(out[0, 0]), "recorded_time_at_checkpoint": float(ref[0, 0]),
            "max_abs_by_column": {c: float(diff[:, i].max()) for i, c in enumerate(cols)}}


def main() -> None:
    model = load_model()
    results: dict = {"mujoco": mujoco.mj_versionString(), "mujoco_py": mujoco.__version__,
                     "numpy": np.__version__, "python": platform.python_version(),
                     "os": platform.platform(), "release": platform.release(),
                     "machine": platform.machine(), "n_other_inputs": "asserted none in record()",
                     "mjSTATE_PHYSICS_includes_time": bool(
                         mujoco.mjtState.mjSTATE_PHYSICS & mujoco.mjtState.mjSTATE_TIME),
                     "mjSTATE_FULLPHYSICS_includes_time": bool(
                         mujoco.mjtState.mjSTATE_FULLPHYSICS & mujoco.mjtState.mjSTATE_TIME),
                     "state_sizes": {"INTEGRATION": int(mujoco.mj_stateSize(
                         model, mujoco.mjtState.mjSTATE_INTEGRATION)),
                         "FULLPHYSICS": int(mujoco.mj_stateSize(
                             model, mujoco.mjtState.mjSTATE_FULLPHYSICS))},
                     "scenarios": {}}
    for name, secs, ctrl_fn in [
            ("A_forward_30s", 30.0, lambda n: script_forward(n)),
            ("B_contact_heavy_30s", 30.0, lambda n: script_contact_heavy(n, 1)),
            ("C_contact_heavy_60s", 60.0, lambda n: script_contact_heavy(n, 2))]:
        n = steps(secs)
        ctrl = ctrl_fn(n)
        t0 = time.perf_counter()
        rec = record(n, ctrl)
        out = WORK / f"drift_{name}"
        if out.exists():
            shutil.rmtree(out)
        save(rec, out)
        meta, arrays = load(out)
        sc: dict = {"n_steps": n, "n_checkpoints": len(meta["checkpoints"]),
                    "contact": contact_profile(ctrl),
                    "base_final_xy": [float(arrays["measurements"][-1, 1]),
                                      float(arrays["measurements"][-1, 2])],
                    "base_x_max": float(arrays["measurements"][:, 1].max()),
                    "variants": {}}
        orig = arrays["measurements"]
        trigger = n - steps(10.0)
        cps = [c["step"] for c in meta["checkpoints"]]
        for label, step in [("from_step_0", 0), ("from_mid_checkpoint", cps[len(cps) // 2]),
                            ("from_last_checkpoint", cps[-1])]:
            sel = selection_at(meta, step, trigger)
            rep = replay_in_fresh_process(out, sel, timeout=600)
            cmp = compare(meta, orig, rep)
            v = summarise(cmp)
            if rep.ok:
                v.update(bitwise_equal_rows(orig, rep))
            v["start_step"] = step
            sc["variants"][label] = v
        # selection by the real rule (20 s nominal window) for reference
        sel = select_replay_start(meta, trigger, 20.0)
        sc["rule_selected_step"] = sel.step
        sc["trigger_step"] = trigger
        # no warm start (FULLPHYSICS), fresh process, from the rule-selected checkpoint
        # and from a mid checkpoint
        for label, step in [("nowarm_FULLPHYSICS_from_step_0", 0),
                            ("nowarm_FULLPHYSICS_from_mid", cps[len(cps) // 2])]:
            s2 = selection_at(meta, step, trigger)
            rep = replay_without_warmstart(out, s2, timeout=600)
            sc["variants"][label] = summarise(compare(meta, orig, rep))
            sc["variants"][label]["start_step"] = step
        mid = selection_at(meta, cps[len(cps) // 2], trigger)
        sc["variants"]["PHYSICS_only_in_process_from_mid"] = physics_only_in_process(
            meta, arrays, mid, model)
        sc["seconds"] = time.perf_counter() - t0
        results["scenarios"][name] = sc
        print(f"{name} done in {sc['seconds']:.0f} s", flush=True)

    # Environment variation: replay scenario B from step 0 with different thread/hash env.
    out = WORK / "drift_B_contact_heavy_30s"
    meta, arrays = load(out)
    sel0 = selection_at(meta, 0, steps(20.0))
    envs = []
    for omp, seed in [("1", "0"), ("4", "0"), ("1", "12345"), ("8", "random")]:
        os.environ["OMP_NUM_THREADS"] = omp
        os.environ["PYTHONHASHSEED"] = seed
        rep = replay_in_fresh_process(out, sel0, timeout=600)
        v = summarise(compare(meta, arrays["measurements"], rep))
        v.update(bitwise_equal_rows(arrays["measurements"], rep))
        envs.append({"OMP_NUM_THREADS": omp, "PYTHONHASHSEED": seed,
                     "status": v["status"], "worst_max_abs": v["worst_max_abs"],
                     "rows": v["rows"], "rows_bitwise_equal": v["rows_bitwise_equal"]})
    results["env_variation_B"] = envs
    cpu = ""
    try:
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if line.startswith("model name"):
                cpu = line.split(":", 1)[1].strip()
                break
    except OSError:
        cpu = "unreadable"
    results["cpu_model"] = cpu
    (ROOT / "spikes" / "batch1a" / "drift_results.json").write_text(json.dumps(results, indent=2))
    print("written drift_results.json")


if __name__ == "__main__":
    main()
