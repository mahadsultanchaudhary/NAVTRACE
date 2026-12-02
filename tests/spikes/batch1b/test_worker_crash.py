"""Batch 1B task 3.6 tests: worker-crash evidence preservation.

Fast tests drive the Recorder with synthetic enveloped messages (gap, duplicate, stale-run,
retention, start-checkpoint, Capture_Status / Replay_Availability logic). The session tests run
a real spawned worker on the tiny model and kill it or make it exit abnormally, then replay the
saved incident in a fresh process. Assertions describe mechanisms (what must be detected and
saved); the measured tail-loss numbers are in worker_crash_findings.md and are not asserted
except for coarse bounds. Everything is written under tmp_path.
"""
from __future__ import annotations

import json
import os
import stat
from collections import defaultdict
from pathlib import Path

import numpy as np
import pytest

from spikes.batch1a.compare import MATCHED, UNAVAILABLE
from spikes.batch1b import worker_crash as wc

CTRL, TELE, CKPT = wc.CTRL, wc.TELE, wc.CKPT
T, POST = 1750, 500            # scaled windows: pre 2 s (1000 steps), post 1 s (500 steps)


class Feed:
    """Builds correctly sequenced messages for a Recorder."""

    def __init__(self, rec: wc.Recorder, run: str = "r1"):
        self.rec, self.run, self.seq = rec, run, defaultdict(int)

    def _send(self, typ: str, step: int, payload, skip_seq: int = 0):
        self.seq[typ] += skip_seq
        self.rec.on_message((typ, self.run, self.seq[typ], step, payload))
        self.seq[typ] += 1

    def ctrl(self, step: int):
        self._send(CTRL, step, np.array([step, -step], dtype=float))

    def cp(self, step: int):
        self._send(CKPT, step, np.full(6, float(step)))

    def tele(self, step: int):
        self._send(TELE, step, np.full(12, float(step)))

    def run_to(self, last: int, first: int = 0, skip_cp=(), skip_ctrl=()):
        for s in range(first, last + 1):
            if s % wc.INTERVAL_STEPS == 0:
                if s in skip_cp:
                    self.seq[CKPT] += 1      # that checkpoint message is lost
                else:
                    self.cp(s)
            if s % wc.TELE_EVERY == 0:
                self.tele(s)
            if s in skip_ctrl:
                self.seq[CTRL] += 1          # the message is lost: seq and step both skip
                continue
            self.ctrl(s)


def make(tmp_path, **kw) -> tuple[wc.Recorder, Feed]:
    rec = wc.Recorder("r1", tmp_path, pre_s=2.0, post_s=1.0, **kw)
    return rec, Feed(rec)


EXIT_KILLED = {"exit_code": -9, "signal": 9, "signal_name": "SIGKILL", "detected_by": "process_exit",
               "exit_message_received": False}


# ------------------------------------------------------------- synthetic: gap detection

def test_seq_and_step_gaps_are_detected_per_message_type(tmp_path):
    rec, f = make(tmp_path)
    f.run_to(499)                                    # ctrl 0..499, cp 0, tele 0..490
    f.seq[TELE] += 2                                 # two telemetry messages lost
    f.tele(520)
    f.seq[CKPT] += 2                                 # checkpoints 1 and 2 (steps 500, 1000) lost
    f.cp(1500)
    f.seq[CTRL] += 3                                 # control rows 500..502 lost
    f.ctrl(503)
    by = {(g["type"], g["kind"]): g for g in rec.gaps}
    assert by[(CTRL, "seq")]["start"] == 0 + 500 and by[(CTRL, "seq")]["end"] == 502
    assert (by[(CTRL, "step")]["start"], by[(CTRL, "step")]["end"]) == (500, 502)
    assert (by[(CKPT, "seq")]["step_start"], by[(CKPT, "seq")]["step_end"]) == (500, 1000)
    assert by[(TELE, "seq")]["end"] - by[(TELE, "seq")]["start"] == 1        # 2 messages
    assert by[(TELE, "seq")]["step_start"] == 500 and by[(TELE, "seq")]["step_end"] == 510


def test_batched_control_gap_between_and_inside_batches(tmp_path):
    rec, _ = make(tmp_path)

    def batch(seq, steps):
        s = np.array(steps, dtype=np.int64)
        rec.on_message((CTRL, "r1", seq, steps[0], (s, np.zeros((len(s), 2)))))

    batch(0, list(range(0, 10)))
    batch(1, [10, 11, 12, 15, 16])                   # rows 13, 14 missing inside the batch
    batch(3, list(range(20, 30)))                    # message 2 (rows 17..19) lost
    steps = sorted((g["step_start"], g["step_end"]) for g in rec.gaps if g["kind"] == "step")
    assert steps == [(13, 14), (17, 19)]
    assert any(g["kind"] == "seq" and (g["start"], g["end"]) == (2, 2) for g in rec.gaps)


def test_duplicate_and_out_of_order_messages_are_flagged_and_discarded(tmp_path):
    rec, f = make(tmp_path)
    for s in range(3):
        f.ctrl(s)
    rows_before = dict(rec.ctrl)
    rec.on_message((CTRL, "r1", 1, 1, np.array([99.0, 99.0])))            # duplicate of seq 1
    assert rec.anomalies[-1]["kind"] == "duplicate"
    f.seq[CTRL] += 1                                                       # seq 3 missing
    f.ctrl(4)
    assert any(g["kind"] == "seq" and (g["start"], g["end"]) == (3, 3) for g in rec.gaps)
    rec.on_message((CTRL, "r1", 3, 3, np.array([3.0, -3.0])))              # arrives late
    assert rec.anomalies[-1]["kind"] == "out_of_order"
    assert 3 not in rec.ctrl                                              # discarded, buffer stays ordered
    assert all(np.array_equal(rec.ctrl[s], rows_before[s]) for s in rows_before)
    assert any(g["kind"] == "step" and (g["start"], g["end"]) == (3, 3) for g in rec.gaps)


def test_stale_run_id_is_discarded_and_is_not_a_heartbeat(tmp_path):
    rec, f = make(tmp_path)
    f.ctrl(0)
    rec.last_msg_wall -= 100.0
    before, counts = rec.last_msg_wall, dict(rec.counts)
    rec.on_message((CTRL, "old-run", 0, 0, np.zeros(2)))
    rec.on_message((CKPT, "old-run", 0, 0, np.zeros(6)))
    assert len(rec.stale) == 2 and rec.last_msg_wall == before and rec.counts == counts
    assert rec.next_seq[CTRL] == 1 and not rec.gaps


# ----------------------------------------------- synthetic: retention and start checkpoint

def test_retention_keeps_from_latest_checkpoint_at_or_before_now_minus_pre_window(tmp_path):
    rec, f = make(tmp_path)
    f.run_to(4000)
    # t_now 4000, P = 1000 steps: C* = latest checkpoint <= 3000 -> 3000 (exact boundary kept)
    assert min(rec.ctrl) == 3000 and min(rec.cps) == 3000 and rec.last_ctrl == 4000
    f.run_to(4100, first=4001)
    assert min(rec.cps) == 3000                       # 4100 - 1000 = 3100 -> still 3000


@pytest.mark.parametrize("trigger,expected", [(2600, 1500), (2500, 1500), (2499, 1000), (700, 0), (1000, 0), (1001, 0)])
def test_replay_start_checkpoint_selection(tmp_path, trigger, expected):
    rec, f = make(tmp_path)
    f.run_to(trigger)
    assert rec.select_start(trigger) == expected      # latest cp <= trigger - 1000, else step 0 (young run)


# ---------------------------------------------------- synthetic: capture and saving rules

def test_complete_capture_without_crash(tmp_path):
    rec, f = make(tmp_path, trigger_step=T)
    f.run_to(T + POST + 5)
    assert len(rec.incidents) == 1
    inc = rec.incidents[0]
    m = inc["meta"]
    assert (inc["capture_status"], inc["replay_availability"]) == ("Complete", "Available")
    assert m["replay_start_checkpoint"]["step"] == 500
    assert m["windows"]["actual_pre_event_s"] == pytest.approx((T - 500) * wc.DT)
    assert m["windows"]["post_event_complete"] and m["windows"]["post_event_steps_recorded"] == POST
    assert m["evidence"]["ctrl_last"] == T + POST       # recording stopped when the window closed
    d = Path(inc["dir"])
    assert (d / "incident.json").exists() and (d / "recording.npz").exists() and (d / "model").is_dir()
    assert wc.verify_incident(d)[1] == []


def test_run_ended_before_window_closed_is_partial(tmp_path):
    rec, f = make(tmp_path, trigger_step=T)
    f.run_to(T + 100)
    rec.exit_payload = {"reason": "limit"}              # WORKER_EXIT arrived: a normal end
    inc = rec.on_worker_gone({"exit_code": 0, "signal": None, "exit_message_received": True})
    assert inc["capture_status"] == "Partial" and inc["replay_availability"] == "Available"
    assert inc["meta"]["windows"]["post_event_steps_recorded"] == 100
    assert inc["meta"]["trigger_records"][-1]["kind"] == "synthetic_detector"   # no runtime error


def test_worker_gone_during_capture_saves_only_what_arrived(tmp_path):
    rec, f = make(tmp_path, trigger_step=T)
    f.run_to(T + 250)
    inc = rec.on_worker_gone(dict(EXIT_KILLED, last_step_received=T + 250))
    m = inc["meta"]
    assert inc["capture_status"] == "Partial" and inc["replay_availability"] == "Available"
    assert m["windows"]["post_event_steps_recorded"] == 250
    assert m["windows"]["actual_post_event_s"] == pytest.approx(0.5) and not m["windows"]["post_event_complete"]
    assert m["evidence"]["ctrl_last"] == T + 250 == m["last_step_received"]      # nothing fabricated
    assert any("post_event_evidence: 250 of 500" in s for s in m["missing_items"])
    kinds = [t["kind"] for t in m["trigger_records"]]
    assert kinds == ["synthetic_detector", "runtime_error"] and m["trigger_records"][1]["severity"] == "Critical"
    assert m["worker_exit"]["signal"] == 9 and m["worker_exit"]["exit_message_received"] is False
    assert m["exit_message_received"] is False and m["last_step_per_type"][CTRL] == T + 250
    assert m["capture_active_when_worker_ended"] is True


def test_runtime_error_without_active_capture_opens_a_partial_incident(tmp_path):
    rec, f = make(tmp_path)
    f.run_to(3300)
    inc = rec.on_worker_gone(dict(EXIT_KILLED))
    m = inc["meta"]
    assert inc["capture_status"] == "Partial" and inc["replay_availability"] == "Available"
    assert m["first_trigger_step"] == 3300 and m["replay_start_checkpoint"]["step"] == 2000   # <= 3300-1000
    assert m["windows"]["actual_post_event_s"] == 0.0 and m["capture_active_when_worker_ended"] is False


def test_unavailable_when_control_history_has_a_gap_in_the_window(tmp_path):
    rec, f = make(tmp_path, trigger_step=T)
    f.run_to(T + 100, skip_ctrl={1000, 1001})
    inc = rec.on_worker_gone(dict(EXIT_KILLED))
    assert inc["capture_status"] == "Partial" and inc["replay_availability"] == "Unavailable"
    text = " ".join(inc["reasons"])
    assert "1000..1001" in text and "missing rows" in text


def test_unavailable_when_checkpoint_gap_in_window_or_start_checkpoint_missing(tmp_path):
    rec, f = make(tmp_path, trigger_step=T)
    f.run_to(T + 50, skip_cp={1000})                  # intermediate checkpoint lost inside the window
    inc = rec.on_worker_gone(dict(EXIT_KILLED))
    assert inc["replay_availability"] == "Unavailable" and inc["capture_status"] == "Partial"
    assert any(CKPT in r and "1000..1000" in r for r in inc["reasons"])
    rec2, f2 = make(tmp_path, trigger_step=T)
    f2.run_to(T + 50, skip_cp={0, 500})               # no checkpoint at or before trigger - 2 s survives
    inc2 = rec2.on_worker_gone(dict(EXIT_KILLED))
    assert inc2["replay_availability"] == "Unavailable"
    assert any("Replay_Start_Checkpoint missing" in r for r in inc2["reasons"])


def test_telemetry_gap_does_not_make_replay_unavailable(tmp_path):
    rec, f = make(tmp_path, trigger_step=T)
    f.run_to(1200)
    f.seq[TELE] += 5
    f.run_to(T + 50, first=1201)
    inc = rec.on_worker_gone(dict(EXIT_KILLED))
    assert any(g["type"] == TELE for g in rec.gaps)
    assert inc["replay_availability"] == "Available"


def test_nothing_received_gives_partial_unavailable_with_reasons(tmp_path):
    rec, _ = make(tmp_path)
    inc = rec.on_worker_gone(dict(EXIT_KILLED))
    assert inc["capture_status"] == "Partial" and inc["replay_availability"] == "Unavailable"
    assert inc["meta"]["last_step_received"] is None and "control_history" in inc["meta"]["missing_items"]


def test_checkpoint_only_without_control_rows_is_unavailable(tmp_path):
    rec, f = make(tmp_path)
    f.cp(0)
    inc = rec.on_worker_gone(dict(EXIT_KILLED))
    assert inc["replay_availability"] == "Unavailable"
    assert any("no control rows" in r for r in inc["reasons"])


@pytest.mark.parametrize("variant", ["file_as_parent", "read_only_dir"])
def test_capture_status_failed_when_metadata_cannot_be_saved(tmp_path, variant):
    if variant == "file_as_parent":
        root = tmp_path / "not_a_dir"
        root.write_text("x")
    else:
        if os.geteuid() == 0:
            pytest.skip("permission bits do not stop root")
        root = tmp_path / "ro"
        root.mkdir()
        root.chmod(stat.S_IRUSR | stat.S_IXUSR)
    try:
        rec, f = make(root, trigger_step=T)
        f.run_to(T + 10)
        inc = rec.on_worker_gone(dict(EXIT_KILLED))
        assert inc["capture_status"] == "Failed" and inc["replay_availability"] == "Unavailable"
        assert inc["dir"] is None and inc["save_error"]
        assert rec.notifications and "could not be saved" in rec.notifications[0]
    finally:
        if variant == "read_only_dir":
            root.chmod(stat.S_IRWXU)


# -------------------------------------------------------------------- real worker sessions

def _incident(res):
    assert len(res["incidents"]) == 1, res["incidents"]
    return {**res["incidents"][0], "meta": res["incident_meta"][0]}


def _replay(res):
    return wc.replay_incident(_incident(res)["dir"])


def test_sigkill_steady_state_keeps_buffer_and_evidence_is_replayable(tmp_path):
    res = wc.run_crash_session(wc.CrashCfg(kill={"kind": "progress", "step": 4000}), tmp_path)
    ex = res["exit"]
    assert ex["exit_code"] == -9 and ex["signal"] == 9 and ex["signal_name"] == "SIGKILL"
    assert ex["exit_message_received"] is False and ex["detected_by"] == "process_exit"
    assert res["gaps"] == [] and res["anomalies"] == []            # a clean prefix: no mid-stream gap
    tl = res["tail_loss"]
    assert 0 <= tl["rows"] < 4096 and tl["last_received_step"] <= res["truth"]["produced_row"]
    assert res["buffer_kept"]["ctrl_rows"] > 0 and res["drain"]["messages"] >= 0
    inc = _incident(res)
    assert inc["capture_status"] == "Partial" and inc["replay_availability"] == "Available"
    assert inc["meta"]["worker_exit"]["signal"] == 9
    assert inc["meta"]["last_step_received"] == tl["last_received_step"]
    rep = _replay(res)
    assert rep["status"] == MATCHED, rep
    assert rep["replayed_steps"][1] == tl["last_received_step"] + 1 and rep["compared_telemetry_rows"] > 50


@pytest.mark.parametrize("mode,code", [("os_exit", 3), ("exception", 1), ("mujoco_error", 1),
                                       ("sys_exit", 2), ("sys_exit_zero", 0)])
def test_abnormal_exit_codes_missing_exit_message_and_saved_incident(tmp_path, mode, code):
    res = wc.run_crash_session(wc.CrashCfg(crash_mode=mode, crash_step=1500), tmp_path)
    ex = res["exit"]
    assert ex["exit_code"] == code and ex["signal"] is None
    assert ex["exit_message_received"] is False
    assert res["gaps"] == []
    inc = _incident(res)
    assert inc["capture_status"] == "Partial" and inc["replay_availability"] == "Available"
    assert inc["meta"]["trigger_records"][0]["kind"] == "runtime_error"
    assert inc["meta"]["trigger_records"][0]["exit_code"] == code
    if mode != "os_exit":
        # a normal interpreter exit joins the queue feeder thread, so every row put() before the
        # exit reaches the pipe (mechanism of multiprocessing.Queue, see findings)
        assert res["tail_loss"]["rows"] == 0 and res["exit"]["last_step_received"] == 1499


def test_exception_reported_by_the_worker_arrives_as_exit_message(tmp_path):
    res = wc.run_crash_session(wc.CrashCfg(crash_mode="exception_handled", crash_step=1500), tmp_path)
    assert res["exit"]["exit_code"] == 0 and res["exit"]["exit_message_received"] is True
    assert res["exit"]["exit_message"]["reason"].startswith("exception: RuntimeError")
    assert _incident(res)["meta"]["trigger_records"][0]["kind"] == "runtime_error"   # still Critical


def test_hung_worker_is_terminated_by_heartbeat_timeout(tmp_path):
    cfg = wc.CrashCfg(crash_mode="hang", crash_step=1500, hb_timeout_s=1.0)
    res = wc.run_crash_session(cfg, tmp_path)
    ex = res["exit"]
    assert ex["detected_by"] == "heartbeat_timeout" and ex["exit_code"] == -15 and ex["signal_name"] == "SIGTERM"
    assert ex["exit_message_received"] is False
    assert res["tail_loss"]["rows"] == 0                 # the live process kept flushing until it went silent
    assert res["elapsed_s"] >= 1.0
    assert _incident(res)["replay_availability"] == "Available"


@pytest.mark.parametrize("K", [10, 50])
def test_batched_control_rows_unsent_in_the_batcher_are_tail_loss(tmp_path, K):
    cfg = wc.CrashCfg(ctrl_batch=K, kill={"kind": "progress", "step": 3000})
    res = wc.run_crash_session(cfg, tmp_path)
    tl = res["tail_loss"]
    assert 0 <= tl["in_batcher_rows"] <= K            # K only while the flush of a full batch is in progress
    assert tl["rows"] == tl["in_batcher_rows"] + tl["in_transport_rows"]
    assert res["gaps"] == []
    assert _incident(res)["replay_availability"] == "Available"


@pytest.mark.parametrize("name,crash_step", [("a_just_after_trigger", T + 5), ("b_mid_post_window", T + POST // 2),
                                             ("c_just_before_window_end", T + POST - 10)])
def test_worker_killed_during_active_capture(tmp_path, name, crash_step):
    cfg = wc.CrashCfg(trigger_step=T, crash_mode="sigkill_self", crash_step=crash_step, crash_delay_s=0.3)
    res = wc.run_crash_session(cfg, tmp_path)
    inc = _incident(res)
    m = inc["meta"]
    last = crash_step - 1
    assert res["exit"]["signal"] == 9 and res["exit"]["exit_message_received"] is False
    assert inc["capture_status"] == "Partial" and inc["replay_availability"] == "Available"
    assert m["replay_start_checkpoint"]["step"] == 500                    # latest cp <= 1750 - 1000
    assert m["windows"]["actual_pre_event_s"] == pytest.approx(2.5)
    assert m["windows"]["post_event_complete"] is False
    assert m["windows"]["post_event_steps_recorded"] == last - T
    assert m["windows"]["actual_post_event_s"] == pytest.approx((last - T) * wc.DT)
    assert m["evidence"]["ctrl_last"] == last == m["last_step_received"]  # no fabricated post-event rows
    assert [t["kind"] for t in m["trigger_records"]] == ["synthetic_detector", "runtime_error"]
    assert m["worker_exit"]["exit_code"] == -9 and m["worker_exit"]["last_step_received"] == last
    assert m["window_gaps"] == [] and m["gaps"] == []
    rep = _replay(res)
    assert rep["status"] == MATCHED and rep["replayed_steps"] == [500, last + 1]


def test_young_run_trigger_uses_step_zero_checkpoint(tmp_path):
    cfg = wc.CrashCfg(trigger_step=700, crash_mode="sigkill_self", crash_step=900, crash_delay_s=0.3)
    m = _incident(wc.run_crash_session(cfg, tmp_path))["meta"]
    assert m["replay_start_checkpoint"]["step"] == 0 and m["windows"]["actual_pre_event_s"] == pytest.approx(1.4)


def test_external_kill_right_after_trigger_is_processed(tmp_path):
    res = wc.run_crash_session(wc.CrashCfg(trigger_step=T, kill={"kind": "trigger"}), tmp_path)
    m = _incident(res)["meta"]
    assert m["capture_active_when_worker_ended"] is True and m["first_trigger_step"] == T
    assert _incident(res)["capture_status"] == "Partial"
    assert m["windows"]["post_event_steps_recorded"] < POST
    assert m["evidence"]["ctrl_last"] == m["last_step_received"]
    assert _incident(res)["replay_availability"] == "Available"


def test_complete_capture_with_real_worker_that_exits_normally(tmp_path):
    res = wc.run_crash_session(wc.CrashCfg(trigger_step=T, n_steps=T + POST + 300), tmp_path)
    inc = _incident(res)
    assert res["exit"]["exit_code"] == 0 and res["exit"]["exit_message_received"] is True
    assert (inc["capture_status"], inc["replay_availability"]) == ("Complete", "Available")
    assert res["gaps"] == [] and res["tail_loss"]["rows"] == 0 and res["exit"]["last_step_received"] == T + POST + 299
    assert _replay(res)["status"] == MATCHED


def test_worker_killed_while_blocked_on_a_full_queue_loses_the_feeder_backlog(tmp_path):
    cfg = wc.CrashCfg(hold_ctrl_rx=True, kill={"kind": "stalled", "after_s": 0.3})
    res = wc.run_crash_session(cfg, tmp_path)
    tl = res["tail_loss"]
    assert res["truth"]["produced_row"] >= 4000                       # it ran until the 4096-message bound
    assert tl["rows"] > 1000                                          # backlog sat in the feeder, not in the pipe
    assert res["gaps"] == []                                          # still a clean prefix
    assert _incident(res)["replay_availability"] == "Available"
    assert _replay(res)["status"] == MATCHED


def test_crash_before_the_first_checkpoint_arrives(tmp_path):
    res = wc.run_crash_session(wc.CrashCfg(crash_mode="os_exit", crash_step=0), tmp_path)
    inc = _incident(res)
    assert res["exit"]["exit_code"] == 3 and res["exit"]["last_step_received"] == -1
    assert inc["capture_status"] == "Partial" and inc["replay_availability"] == "Unavailable"
    assert any("Replay_Start_Checkpoint missing" in r for r in inc["reasons"])
    rep = wc.replay_incident(inc["dir"])
    assert rep["status"] == UNAVAILABLE and "Unavailable" in rep["reason"]


def test_crash_right_after_a_checkpoint_never_yields_an_inconsistent_incident(tmp_path):
    cfg = wc.CrashCfg(crash_mode="os_exit", crash_step=500, crash_site="after_cp")
    res = wc.run_crash_session(cfg, tmp_path)
    inc = _incident(res)
    assert res["gaps"] == []
    assert inc["replay_availability"] == "Available" and wc.replay_incident(inc["dir"])["status"] == MATCHED


def test_stale_run_messages_through_real_queues_are_discarded(tmp_path):
    cfg = wc.CrashCfg(inject_stale=True, crash_mode="os_exit", crash_step=800)
    res = wc.run_crash_session(cfg, tmp_path)
    assert res["stale_discarded"] == 3 and res["gaps"] == [] and res["counts"][CTRL] > 700


def test_tampered_recording_declines_replay(tmp_path):
    res = wc.run_crash_session(wc.CrashCfg(crash_mode="os_exit", crash_step=800), tmp_path)
    d = Path(_incident(res)["dir"])
    with open(d / "recording.npz", "ab") as fh:
        fh.write(b"tamper")
    assert "recording.npz hash mismatch" in wc.verify_incident(d)[1]
    rep = wc.replay_incident(d)
    assert rep["status"] == UNAVAILABLE and "hash mismatch" in rep["reason"]


def test_comparison_is_sensitive_altered_controls_replay_as_different(tmp_path):
    """Negative control: a re-sealed incident whose recorded ctrl rows were changed must not match."""
    res = wc.run_crash_session(wc.CrashCfg(crash_mode="os_exit", crash_step=1200), tmp_path)
    d = Path(_incident(res)["dir"])
    with np.load(d / "recording.npz") as z:
        arrays = {k: z[k] for k in z.files}
    arrays["ctrl"] = arrays["ctrl"] * 0.5
    np.savez(d / "recording.npz", **arrays)
    meta = json.loads((d / "incident.json").read_text())
    meta["recording_hash"] = wc.sha256_file(d / "recording.npz")
    (d / "incident.json").write_text(json.dumps(meta))
    assert wc.verify_incident(d)[1] == []                      # hashes verify: the file is consistent
    rep = wc.replay_incident(d)
    assert rep["status"] == wc.DIFFERENT and rep["exceeding"]


@pytest.mark.slow
def test_real_default_windows_20s_pre_10s_post_worker_killed_mid_post_window(tmp_path):
    t, post = 15000, 5000
    cfg = wc.CrashCfg(trigger_step=t, pre_s=20.0, post_s=10.0, crash_mode="sigkill_self",
                      crash_step=t + 2500, crash_delay_s=0.3)
    res = wc.run_crash_session(cfg, tmp_path)
    inc = _incident(res)
    m = inc["meta"]
    assert m["replay_start_checkpoint"]["step"] == 5000                   # latest cp <= 15000 - 10000
    assert m["windows"]["actual_pre_event_s"] == pytest.approx(20.0)
    assert m["windows"]["post_event_steps_recorded"] == 2499 and inc["capture_status"] == "Partial"
    assert inc["replay_availability"] == "Available" and res["gaps"] == []
    assert min(res["buffer_kept"]["checkpoints"]) == 5000                 # nothing earlier was kept
    assert wc.replay_incident(inc["dir"])["status"] == MATCHED


# ---------------------------------------------------------------------- alternative transports

@pytest.mark.slow
@pytest.mark.parametrize("kind", ["queue", "pipe", "shm"])
def test_transport_probe_tail_loss_and_held_consumer(kind):
    r = wc.transport_probe(kind, n_steps=10_000_000, kill_after_s=0.8)
    assert r["exitcode"] == -9 and r["out_of_sequence"] == 0 and r["tail_loss_rows"] >= 0
    h = wc.transport_probe(kind, n_steps=10_000_000, kill_after_s=1.5, hold_s=2.0)
    assert h["out_of_sequence"] == 0 and h["corrupt_message"] is None
    if kind == "queue":
        assert h["tail_loss_rows"] > 1000          # feeder backlog lost
    else:
        assert h["tail_loss_rows"] <= 1            # pipe: only the blocked row; shm: nothing


@pytest.mark.slow
def test_large_message_killed_mid_write_blocks_a_plain_get():
    r = wc.partial_message_probe()
    assert r["main_get_outcome"].startswith("BLOCKED"), r
