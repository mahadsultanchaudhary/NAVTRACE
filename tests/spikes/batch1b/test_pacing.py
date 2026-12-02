"""Batch 1B task 3.5 tests: worker/queue streaming, gap detection, stall policy, pacing.

Fast tests use synthetic messages or short real runs. The long timing runs are marked
`slow` (run with `pytest -q -m slow`). The reported measurements come from
`python -m spikes.batch1b.pacing` (see pacing_findings.md); tests assert behaviour, not the
numbers measured on one machine, except the 10 percent real-time check for the tiny model.
"""
from __future__ import annotations

import numpy as np
import pytest

from spikes.batch1b import pacing as pc

DIMS = {"nu": 2, "state_dim": 6, "tele_dim": 4, "dt": 0.002, "tele_every": 10,
        "interval_steps": 500, "ring_rows": 1200, "model_dims": {}}


def ctrl_msg(run, seq, step):
    return ("CONTROL_INPUT", run, seq, step, np.array([step, -step], dtype=float))


# ------------------------------------------------------------------ pure logic

def test_rtf_intervals_exact_and_partial_interval_dropped():
    # 1.0x for 5 s then 0.5x for 5 s, plus a 2 s tail that must not be reported
    s = [(t / 10, int(t / 10 / 0.002)) for t in range(0, 51)]
    s += [(5 + t / 10, int((5 + t / 20) / 0.002)) for t in range(1, 51)]
    s += [(10 + t / 10, int((7.5 + t / 10) / 0.002)) for t in range(1, 21)]
    iv = pc.rtf_intervals(s, 0.002)
    assert len(iv) == 2
    assert iv[0]["rtf"] == pytest.approx(1.0, abs=0.01)
    assert iv[1]["rtf"] == pytest.approx(0.5, abs=0.01)
    assert pc.rtf_deviation(iv) == pytest.approx(0.5, abs=0.01)
    assert pc.rtf_intervals([(0.0, 0)], 0.002) == []


def test_sink_detects_control_seq_and_step_gaps_and_wrong_run():
    sink = pc.Sink("r1", DIMS)
    for seq, step in ((0, 0), (1, 1), (2, 2), (4, 5), (5, 6)):   # message 3 / steps 3-4 lost
        sink.on_control(ctrl_msg("r1", seq, step))
    sink.on_control(ctrl_msg("OTHER", 6, 7))                      # stale run id: discarded
    assert sink.seq_gaps["CONTROL_INPUT"] == [(3, 3)]
    assert sink.ctrl_step_gaps == [(3, 4)]
    assert sink.wrong_run == 1 and sink.ctrl_rows == 5


def test_sink_batched_framing_explicit_step_ids_and_inner_gap():
    sink = pc.Sink("r1", DIMS)
    ok = (np.arange(0, 4), np.ones((4, 2)))
    gap = (np.array([4, 5, 8, 9]), np.ones((4, 2)))               # steps 6-7 missing inside
    sink.on_control(("CONTROL_INPUT", "r1", 0, 0, ok))
    sink.on_control(("CONTROL_INPUT", "r1", 1, 4, gap))
    assert sink.ctrl_step_gaps == [(6, 7)]
    assert sink.ctrl_rows == 8 and sink.last_ctrl_step == 9


def test_sink_telemetry_gap_maps_to_step_range():
    sink = pc.Sink("r1", DIMS)
    for seq, step in ((0, 0), (1, 10), (4, 40)):                  # samples at steps 20 and 30 dropped
        sink.on_telemetry(("TELEMETRY", "r1", seq, step, np.zeros(4)))
    assert sink.seq_gaps["TELEMETRY"] == [(2, 3)]
    assert sink.tele_step_gaps == [(20, 30)]


def test_freeze_returns_oldest_first_and_matches_written_values():
    sink = pc.Sink("r1", DIMS)
    for k in range(1500):                                         # ring is 1200 rows: wraps
        sink.on_control(ctrl_msg("r1", k, k))
    fr = sink.freeze()
    assert fr["ctrl_steps"][0] == 300 and fr["ctrl_steps"][-1] == 1499
    assert np.array_equal(fr["ctrl"][:, 0], fr["ctrl_steps"].astype(float))


def test_serialization_batching_reduces_bytes_and_time_per_row():
    r = pc.serialization_bench(reps=300)
    assert r["control_nu2_K50"]["bytes_per_row"] < r["control_nu2_K1"]["bytes_per_row"]
    assert r["control_nu2_K50"]["dumps_us_per_row"] < r["control_nu2_K1"]["dumps_us_per_row"]


# ------------------------------------------------------------------ real worker, short

def test_short_run_all_evidence_received_without_gaps():
    r = pc.run_scenario(pc.ScenarioConfig(model="tiny", n_steps=3000))
    assert r["worker_exit_reason"] == "limit" and r["steps_done"] == 3000
    c = r["control"]
    assert c["rows_received"] == 3000 and c["step_gaps"] == [] and c["seq_gaps"] == []
    assert c["last_step"] == 2999
    assert r["checkpoint"]["received"] == 6 and r["checkpoint"]["last_step"] == 2500   # step 0, 500 ... 2500
    assert r["telemetry"]["received"] + r["telemetry"]["dropped_by_worker"] == 300
    assert r["wrong_run_discarded"] == 0


@pytest.mark.parametrize("k", [10, 50])
def test_batched_control_framing_still_records_every_step(k):
    r = pc.run_scenario(pc.ScenarioConfig(model="tiny", n_steps=2345, ctrl_batch=k))
    assert r["control"]["rows_received"] == 2345 and r["control"]["step_gaps"] == []
    assert r["control"]["messages_received"] == -(-2345 // k)


def test_large_model_short_run_records_every_step():
    r = pc.run_scenario(pc.ScenarioConfig(model="large", n_steps=1200))
    assert r["control"]["rows_received"] == 1200 and r["control"]["step_gaps"] == []
    assert r["dims"]["nu"] == 200


def test_pause_resume_stop_ack_and_no_rows_after_pause():
    lat = pc.run_command_latency(pc.ScenarioConfig(model="tiny", n_steps=10**9, max_wall_s=60), trials=2)
    assert lat["exit_reason"] == "stopped"
    assert all(v is not None for v in lat["pause_ms"] + lat["resume_ms"])
    assert all(lat["no_rows_after_pause"])
    assert max(lat["pause_ms"]) < 500 and lat["stop_ms"] < 500     # Requirement 27.2 target
    assert lat["control_gaps"] == {"seq": [], "step": []}


def test_small_bounds_stall_control_and_drop_telemetry_with_gap(tmp_path):
    cfg = pc.ScenarioConfig(model="tiny", n_steps=4000,
                            bounds={"telemetry": 5, "checkpoint": 2, "control": 20, "status": 64},
                            consumer_delay={"control": 0.0005, "telemetry": 0.01, "checkpoint": 0.02})
    r = pc.run_scenario(cfg, tmp_path)
    assert r["stall_s"]["control"] > 0.0 and r["stall_events"]["control"] > 0
    assert r["control"]["rows_received"] == 4000 and r["control"]["step_gaps"] == []
    assert r["checkpoint"]["received"] == 8 and r["checkpoint"]["seq_gaps"] == []
    t = r["telemetry"]
    assert t["dropped_by_worker"] > 0 and t["seq_gap_ranges"] > 0
    assert t["received"] + t["dropped_by_worker"] == 400
    assert t["seq_gap_missing"] <= t["dropped_by_worker"]          # trailing drops show only in WORKER_EXIT counts


# ------------------------------------------------------------------ slow measurements

@pytest.mark.slow
def test_realtime_tiny_within_10_percent_per_5s_interval():
    cfg = pc.ScenarioConfig(model="tiny", realtime=True, n_steps=int(16 / 0.002), max_wall_s=16)
    r = pc.run_scenario(cfg)
    assert len(r["rtf_intervals"]) >= 3
    assert r["rtf_max_dev"] is not None and r["rtf_max_dev"] < 0.10, r["rtf_intervals"]
    assert r["control"]["step_gaps"] == []


@pytest.mark.slow
def test_realtime_large_runs_and_reports_factor():
    cfg = pc.ScenarioConfig(model="large", realtime=True, n_steps=int(12 / 0.002), max_wall_s=12)
    r = pc.run_scenario(cfg)
    assert len(r["rtf_intervals"]) >= 2 and all(i["rtf"] > 0.2 for i in r["rtf_intervals"])
    assert r["control"]["step_gaps"] == []          # the factor itself is a measurement, not asserted


@pytest.mark.slow
def test_slow_consumer_design_bounds_nothing_lost_except_telemetry():
    cfg = pc.ScenarioConfig(model="tiny", n_steps=12_000,
                            consumer_delay={"control": 0.0005, "telemetry": 0.02})
    r = pc.run_scenario(cfg)
    assert r["stall_s"]["control"] > 1.0                           # worker was held back by the full queue
    assert r["control"]["rows_received"] == 12_000 and r["control"]["step_gaps"] == []
    assert r["control"]["seq_gaps"] == [] and r["checkpoint"]["seq_gaps"] == []
    t = r["telemetry"]
    assert t["dropped_by_worker"] > 100 and t["seq_gap_missing"] > 0
    assert t["received"] + t["dropped_by_worker"] == 1200


@pytest.mark.slow
def test_slow_checkpoint_consumer_stalls_worker_without_loss():
    # At the design bound (64) a checkpoint consumer would have to be very slow to stall the
    # worker (checkpoints are produced about 1 per 0.2 s of wall time here), so the test uses
    # bound 4 and a 0.5 s consumer.
    cfg = pc.ScenarioConfig(model="tiny", n_steps=8_000, bounds={**pc.DESIGN_BOUNDS, "checkpoint": 4},
                            consumer_delay={"checkpoint": 0.5})
    r = pc.run_scenario(cfg)
    assert r["stall_s"]["checkpoint"] > 0.5 and r["stall_events"]["checkpoint"] > 0
    assert r["checkpoint"]["received"] == 16 and r["checkpoint"]["seq_gaps"] == []
    assert r["control"]["rows_received"] == 8_000 and r["control"]["step_gaps"] == []


@pytest.mark.slow
def test_queues_at_bound_hold_and_release_loses_no_control(tmp_path):
    cfg = pc.ScenarioConfig(model="tiny", n_steps=8000, hold_until_stall=True, capture=True)
    r = pc.run_scenario(cfg, tmp_path)
    assert r["hold_info"]["stalled"] and r["hold_info"]["qsize"]["control"] == 4096
    assert r["control"]["rows_received"] == 8000 and r["control"]["step_gaps"] == []
    assert r["capture"]["file_bytes"] > 0
