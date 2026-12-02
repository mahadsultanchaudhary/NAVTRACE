"""Task 1.10 (REQUIRED, never skipped): retained-window replay from a fresh process.

# Feature: navtrace, Property 18: Replay from a fresh process reproduces the record
**Validates: Requirements 21.2, 21.3, 21.12, 23.2, 32.3, 32.4, 32.5, 36.3**

Scenario: the original process records past a trigger step and through the post-event
period (the run extends beyond the trigger), saves, and is then ended (SIGKILL, or a
normal exit). In fresh processes the Replay_Start_Checkpoint is selected as the latest
checkpoint at or before (trigger time - nominal pre-event window), else step 0. It is
restored, replayed to the end of the post-event period and compared; the result must be
Matched. The retained pre-event duration must be >= the nominal window and exceed it by
less than one checkpoint interval. A replay that starts at a later checkpoint is a
partial replay and is never used as the reproduction.
"""
import time

import numpy as np
import pytest

from spikes.batch1a import original_process as op
from spikes.batch1a.compare import MATCHED, compare
from spikes.batch1a.no_warmstart import replay_without_warmstart
from spikes.batch1a.replay import replay_in_fresh_process
from spikes.batch1a.restore import restore_in_fresh_process, select_replay_start
from spikes.batch1a.save import load

DT = 0.002
INTERVAL_STEPS = 500          # 1.0 s checkpoint interval
INTERVAL_S = INTERVAL_STEPS * DT


def _steps(seconds: float) -> int:
    return round(seconds / DT)


# name, nominal pre-event s, trigger s, post-event s, expected selected step, fallback
CASES = {
    "scaled_2s": (2.0, 5.3, 3.0, 1500, False),
    "scaled_exact_boundary": (2.0, 4.0, 3.0, 1000, False),
    "short_run_step0": (2.0, 1.3, 3.0, 0, True),
    "real_20s": (20.0, 25.3, 10.0, 2500, False),
}


def _run_case(tmp_path, name, killer):
    pre, trig_s, post, exp_step, exp_fallback = CASES[name]
    trigger = _steps(trig_s)
    n_steps = trigger + _steps(post)
    assert n_steps > trigger  # run extends beyond the trigger
    out = tmp_path / name
    code = killer(out, n_steps)
    return out, pre, trigger, n_steps, exp_step, exp_fallback, code


def _check_reproduction(out, pre, trigger, n_steps, exp_step, exp_fallback):
    meta, arrays = load(out)
    assert meta["n_steps"] == n_steps
    sel = select_replay_start(meta, trigger, pre)
    # Requirements 32.3 to 32.5: latest checkpoint at or before trigger - window, else 0.
    assert sel.step == exp_step and sel.fallback_to_step_0 is exp_fallback
    assert sel.step <= trigger - _steps(pre) or sel.fallback_to_step_0
    retained_s = (trigger - sel.step) * DT
    if not exp_fallback:
        assert retained_s >= pre - 1e-9
        assert retained_s - pre < INTERVAL_S - 1e-9      # extends by less than one interval
    else:
        assert retained_s < pre                          # run shorter than the window
    # No later checkpoint at or before the threshold was skipped.
    later = [c for c in meta["checkpoints"] if sel.step < c["step"] <= trigger - _steps(pre)]
    assert later == []

    # Restore alone, in a fresh process (21.2).
    rr = restore_in_fresh_process(out, sel)
    assert rr.ok, rr.error
    assert rr.step == sel.step and not rr.stepped_before_restore

    # Reproduction: from the Replay_Start_Checkpoint to the end of the post-event period.
    rep = replay_in_fresh_process(out, sel)
    assert rep.ok, rep.error
    assert rep.start_step == sel.step and rep.end_step == n_steps
    cmp = compare(meta, arrays["measurements"], rep)
    assert cmp.status == MATCHED, (cmp.reason, cmp.exceeding)
    lo, hi = cmp.compared_steps
    assert (lo, hi) == (sel.step, n_steps)
    # Covers the whole retained window: start checkpoint .. trigger .. end of post-event.
    assert lo <= trigger - _steps(pre) or exp_fallback
    assert lo <= trigger < hi
    full_pre_coverage = trigger - lo
    assert full_pre_coverage == trigger - sel.step
    return meta, arrays, sel, cmp


def _check_partial_is_not_reproduction(out, meta, arrays, sel, trigger, n_steps):
    """A replay starting at a later checkpoint is partial and covers less of the window."""
    later_cps = [c for c in meta["checkpoints"] if c["step"] > sel.step and c["step"] <= trigger]
    assert later_cps, "scenario must contain a later checkpoint before the trigger"
    from spikes.batch1a.restore import CheckpointSelection
    c = later_cps[-1]  # the checkpoint nearest the trigger (trigger-time-only style start)
    later = CheckpointSelection(c["array"], c["step"], c["sim_time"], trigger,
                                sel.nominal_pre_event_s, False)
    is_partial = later.step > sel.step     # labelled partial: not the Replay_Start_Checkpoint
    assert is_partial
    rep = replay_in_fresh_process(out, later)
    assert rep.ok, rep.error
    cmp = compare(meta, arrays["measurements"], rep)
    assert cmp.status == MATCHED   # the later part itself still reproduces ...
    lo, hi = cmp.compared_steps
    assert lo == later.step > sel.step
    # ... but its pre-trigger coverage is less than the full retained window.
    assert (trigger - lo) < (trigger - sel.step)
    assert hi == n_steps


@pytest.mark.parametrize("killer_name", ["sigkill", "normal_exit"])
@pytest.mark.parametrize("case", ["scaled_2s", "scaled_exact_boundary", "short_run_step0"])
def test_retained_window_replay_scaled(tmp_path, case, killer_name):
    killer = op.run_and_sigkill if killer_name == "sigkill" else op.run_and_exit_normally
    out, pre, trig, n, exp, fb, code = _run_case(tmp_path, case, killer)
    assert code == (-9 if killer_name == "sigkill" else 0)  # original process has ended
    meta, arrays, sel, _ = _check_reproduction(out, pre, trig, n, exp, fb)
    if not fb:
        _check_partial_is_not_reproduction(out, meta, arrays, sel, trig, n)


def test_retained_window_replay_real_20s_window(tmp_path):
    t0 = time.perf_counter()
    out, pre, trig, n, exp, fb, code = _run_case(tmp_path, "real_20s", op.run_and_sigkill)
    assert code == -9
    meta, arrays, sel, cmp = _check_reproduction(out, pre, trig, n, exp, fb)
    assert sel.step > 0 and pre == 20.0
    _check_partial_is_not_reproduction(out, meta, arrays, sel, trig, n)
    print(f"\n[1.10] real 20 s window: {n} steps, selected checkpoint step {sel.step}, "
          f"runtime {time.perf_counter() - t0:.1f} s")


def test_info_checkpoint_without_warm_start(tmp_path):
    """INFORMATIONAL: restore only mjSTATE_FULLPHYSICS (no warm start). Never fails on result."""
    out, pre, trig, n, exp, fb, code = _run_case(tmp_path, "scaled_2s", op.run_and_sigkill)
    meta, arrays = load(out)
    sel = select_replay_start(meta, trig, pre)
    rep = replay_without_warmstart(out, sel)
    assert rep.ok, rep.error  # the variant must at least run
    cmp = compare(meta, arrays["measurements"], rep)
    worst = max(s.max_abs_diff for s in cmp.signals)
    print(f"\n[1.10 info] no-warm-start (mjSTATE_FULLPHYSICS) restore from step {sel.step}: "
          f"{cmp.status}, worst max abs diff {worst:.3e}, exceeding={cmp.exceeding}")
