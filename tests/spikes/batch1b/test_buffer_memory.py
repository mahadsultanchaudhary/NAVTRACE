"""Batch 1B task 3.4 tests: rolling buffer bound, retention rule, capture, 100 MB proposal.

Fast tests use synthetic rows (no physics); a few use real MuJoCo. The RSS measurements
themselves are produced by `python -m spikes.batch1b.buffer_memory` (see the findings file).
"""
from __future__ import annotations

import json

import mujoco
import numpy as np
import pytest

from spikes.batch1b import buffer_memory as bm

DT = 0.002


def synth_cfg(**kw) -> bm.BufferConfig:
    base = dict(timestep=DT, ctrl_dim=3, state_dim=5, tele_dim=4)
    base.update(kw)
    return bm.BufferConfig(**base)


def feed(buf: bm.RollingBuffer, n: int, first: int = 0, capture: bm.Capture | None = None) -> None:
    c = buf.cfg
    for k in range(first, first + n):
        ctrl = np.full(c.ctrl_dim, float(k))
        tele = np.full(c.tele_dim, float(k)) if k % c.tele_every == 0 else None
        state = np.full(c.state_dim, float(k)) if k % c.interval_steps == 0 else None
        buf.record_step(k, ctrl, tele, state)
        if capture is not None and k > capture.pre.trigger_step and not capture.done:
            capture.add(k, ctrl, tele, state)


def assert_window_intact(buf: bm.RollingBuffer) -> None:
    """Every control row from start to now is present with the value written for it."""
    rows = buf.ctrl_rows(buf.start, buf.next_step)
    expected = np.arange(buf.start, buf.next_step, dtype=float)
    assert rows.shape[0] == buf.next_step - buf.start
    assert np.array_equal(rows[:, 0], expected)
    assert buf.start % buf.cfg.interval_steps == 0
    assert np.all(buf.checkpoint(buf.start) == float(buf.start))


# --- retention rule -------------------------------------------------------------

@pytest.mark.parametrize("k", [0, 5000, 9999, 10000, 10499, 10500, 10501, 11000, 15250, 22999, 23000])
def test_retention_picks_latest_checkpoint_at_or_before_window_start(k):
    buf = bm.RollingBuffer(synth_cfg())
    feed(buf, k + 1)
    c = buf.cfg
    window_start = k - c.pre_steps
    if window_start < 0:
        assert buf.start == 0  # run younger than the window: nothing discarded
    else:
        assert buf.start <= window_start
        assert buf.start + c.interval_steps > window_start  # the LATEST such checkpoint
        assert buf.start % c.interval_steps == 0
    assert not buf.shortened_now
    assert_window_intact(buf)


def test_retained_window_exceeds_nominal_by_less_than_one_interval():
    buf = bm.RollingBuffer(synth_cfg())
    feed(buf, 40_000)
    span_s = (buf.next_step - 1 - buf.start) * DT
    assert 20.0 <= span_s < 21.0


def test_buffer_memory_is_bounded_over_a_long_run():
    cfg = synth_cfg(ctrl_dim=20, state_dim=200, tele_dim=60)
    buf = bm.RollingBuffer(cfg)
    alloc = buf.nbytes_allocated
    feed(buf, round(30 / DT))
    rss_30 = bm.rss_mb()
    feed(buf, round(90 / DT), first=buf.next_step)  # 120 s total
    assert buf.nbytes_allocated == alloc
    assert buf.max_span_rows <= cfg.pre_steps + cfg.interval_steps + 1
    assert buf.nbytes_used <= alloc
    assert_window_intact(buf)
    assert bm.rss_mb() - rss_30 < 15  # no growth beyond allocator noise (alloc is ~15 MB)


def test_used_bytes_matches_counts():
    cfg = synth_cfg()
    buf = bm.RollingBuffer(cfg)
    feed(buf, 30_000)
    n = buf.counts()
    assert n["ctrl_rows"] == buf.next_step - buf.start
    assert buf.nbytes_used == (n["ctrl_rows"] * cfg.ctrl_dim + n["telemetry_rows"] * cfg.tele_dim
                               + n["checkpoints"] * cfg.state_dim) * 8


def test_non_contiguous_or_missing_evidence_is_rejected():
    buf = bm.RollingBuffer(synth_cfg())
    feed(buf, 3)
    with pytest.raises(bm.BufferError):
        buf.record_step(5, np.zeros(3), None, None)           # skipped steps
    buf2 = bm.RollingBuffer(synth_cfg())
    with pytest.raises(bm.BufferError):
        buf2.record_step(0, np.zeros(3), np.zeros(4), None)   # step 0 needs a checkpoint


# --- byte bound ----------------------------------------------------------------

def test_default_models_fit_the_100mb_proposal():
    for key in ("tiny", "large"):
        m = bm.build_model(key)
        cfg = bm.make_config(m)
        plan = bm.plan_capacity(cfg)
        assert cfg.max_bytes == 100_000_000
        assert not plan.limited and not plan.bound_exceeded
        assert plan.alloc_bytes < 100_000_000
    assert bm.plan_capacity(bm.make_config(bm.build_model("tiny"))).alloc_bytes < 1_000_000


def test_bound_shortens_window_without_dropping_data_inside_it():
    nominal = bm.plan_capacity(synth_cfg()).alloc_bytes
    cfg = synth_cfg(max_bytes=nominal // 2)
    buf = bm.RollingBuffer(cfg)
    assert buf.plan.limited and not buf.plan.bound_exceeded
    assert buf.nbytes_allocated <= cfg.max_bytes
    feed(buf, 40_000)
    assert buf.shortened_now and buf.shortened_steps > 0
    # window shorter than nominal, but contiguous from a checkpoint to now
    assert (buf.next_step - 1 - buf.start) < cfg.pre_steps
    assert_window_intact(buf)
    # telemetry and checkpoints inside the window are present and correct
    tele = buf.tele_rows(buf.start, buf.next_step - 1)
    assert np.array_equal(tele[:, 0], np.arange(buf.start, buf.next_step, cfg.tele_every, dtype=float))
    for s in range(buf.start, buf.next_step, cfg.interval_steps):
        assert np.all(buf.checkpoint(s) == float(s))
    # rows before the start are refused rather than returned stale
    with pytest.raises(bm.BufferError):
        buf.ctrl_rows(buf.start - 1, buf.start + 1)


def test_capture_from_shortened_window_is_partial_and_replay_stays_available(tmp_path):
    nominal = bm.plan_capacity(synth_cfg()).alloc_bytes
    cfg = synth_cfg(max_bytes=nominal // 2)
    buf = bm.RollingBuffer(cfg)
    feed(buf, 30_000)
    pre = buf.freeze(buf.next_step - 1)
    assert pre.shortened and pre.actual_pre_s < cfg.pre_event_s
    cap = bm.Capture(cfg, pre)
    feed(buf, cfg.post_steps, first=buf.next_step, capture=cap)
    st = cap.status()
    assert st["capture_status"] == "Partial"
    assert any("shortened" in item for item in st["missing_items"])
    assert st["replay_availability"] == "Available" and "partial replay" in st["replay_label"]
    info = cap.save_incident(tmp_path / "inc")
    z = np.load(tmp_path / "inc" / "recording.npz")
    ctrl = z["ctrl"]
    first = int(z["ctrl_first_step"])
    assert np.array_equal(ctrl[:, 0], np.arange(first, first + ctrl.shape[0], dtype=float))  # gap-free
    assert first % cfg.interval_steps == 0 and z["checkpoint_steps"][0] == first
    assert info["ctrl_rows"] == pre.trigger_step + cfg.post_steps - first + 1


def test_bound_below_minimum_keeps_one_interval_and_flags_it():
    cfg = synth_cfg(max_bytes=1000)
    buf = bm.RollingBuffer(cfg)
    assert buf.plan.bound_exceeded
    feed(buf, 5000)
    assert buf.shortened_now
    assert buf.next_step - buf.start <= cfg.interval_steps + 1
    assert_window_intact(buf)


def test_max_pre_event_window_for_bound():
    cfg = synth_cfg()
    p = bm.max_pre_event_s(cfg)
    ok = bm.BufferConfig(**{**cfg.__dict__, "pre_event_s": p})
    too_long = bm.BufferConfig(**{**cfg.__dict__, "pre_event_s": p + 1.0})
    assert not bm.plan_capacity(ok).limited
    assert bm.plan_capacity(too_long).limited


# --- young run and capture -------------------------------------------------------

def test_run_younger_than_window_keeps_everything_and_is_not_shortened(tmp_path):
    cfg = synth_cfg()
    buf = bm.RollingBuffer(cfg)
    feed(buf, 3001)
    pre = buf.freeze(3000)
    assert pre.start_step == 0 and not pre.shortened
    assert pre.actual_pre_s == pytest.approx(6.0)
    cap = bm.Capture(cfg, pre)
    feed(buf, cfg.post_steps, first=3001, capture=cap)
    assert cap.status()["capture_status"] == "Complete"


def test_capture_ending_early_is_partial(tmp_path):
    cfg = synth_cfg()
    buf = bm.RollingBuffer(cfg)
    feed(buf, 1001)
    cap = bm.Capture(cfg, buf.freeze(1000))
    feed(buf, 700, first=1001, capture=cap)
    st = cap.status()
    assert st["capture_status"] == "Partial" and not cap.done
    assert st["actual_post_event_s"] == pytest.approx(1.4)


# --- real MuJoCo -----------------------------------------------------------------

def test_large_model_is_near_oq13_limits_and_steps():
    m = bm.build_model("large")
    assert m.nbody <= 500 and m.njnt <= 500 and m.ngeom <= 2000 and m.nu <= 200
    assert m.nbody >= 490 and m.njnt >= 490 and m.ngeom >= 1990 and m.nu == 200
    cfg = bm.make_config(m)
    drv = bm.Driver(m, cfg)
    for _ in range(500):
        drv.advance(None)
    assert np.isfinite(drv.data.qpos).all() and np.isfinite(drv.data.qvel).all()


def test_tiny_model_end_to_end_capture_writes_incident(tmp_path):
    m = bm.build_model("tiny")
    cfg = bm.make_config(m, pre_event_s=2.0, post_event_s=1.0)
    buf = bm.RollingBuffer(cfg)
    drv = bm.Driver(m, cfg)
    for _ in range(round(4 / DT)):
        drv.advance(buf)
    pre = buf.freeze(drv.step - 1)
    cap = bm.Capture(cfg, pre)
    while not cap.done:
        drv.advance(buf, cap)
    cap.save_incident(tmp_path / "inc", {"model": "tiny"})
    meta = json.loads((tmp_path / "inc" / "metadata.json").read_text())
    z = np.load(tmp_path / "inc" / "recording.npz")
    assert meta["capture_status"] == "Complete" and meta["replay_availability"] == "Available"
    assert z["checkpoint_0"].shape == (mujoco.mj_stateSize(m, bm.SIG),)
    assert z["ctrl"].shape[1] == m.nu
    # replay-start checkpoint is the latest one at or before (trigger - 2 s)
    assert meta["replay_start_step"] == ((meta["trigger_step"] - cfg.pre_steps) // cfg.interval_steps) * cfg.interval_steps
    assert z["telemetry"].shape[1] == bm.telemetry_dim(m)


def test_run_child_reports_all_stages(tmp_path):
    res = bm.run_child("tiny", tmp_path / "child", stepping_s=1.0, record_s=22.0)
    assert set(res["rss_MB"]) == {"a_idle_imports", "b_model_loaded", "c_stepping_no_recording",
                                  "d_recording_steady_state", "e1_after_freeze",
                                  "e2_after_post_event", "e3_after_save", "f_after_capture_released"}
    assert res["buffer"]["allocated_bytes"] < 100_000_000
    assert res["buffer"]["counts"]["ctrl_rows"] >= round(20 / DT)
    assert res["capture"]["status"]["capture_status"] == "Complete"
    assert (tmp_path / "child" / "recording.npz").exists()
