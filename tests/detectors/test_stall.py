import math
import random

from navtrace.detectors.stall import EXPLANATION, MESSAGE, StallDetector

DT = 0.02  # 50 Hz telemetry


def _feed(det, start_s, end_s, cmd, speed_fn):
    """Feed rows from start_s to end_s. Returns the sim time of the first trigger or None."""
    n = round((end_s - start_s) / DT)
    for i in range(n):
        t = start_s + i * DT
        rec = det.update(t, i, cmd, speed_fn(t))
        if rec is not None:
            return t
    return None


def test_stall_with_contact_jitter_triggers_soon_after_stopping():
    rng = random.Random(1)
    det = StallDetector()
    assert _feed(det, 0.0, 5.0, 0.4, lambda t: 0.4) is None
    # Stopped at 5 s: mean speed near zero, but spikes above the 0.02 m/s threshold now and then.
    jitter = lambda t: 0.04 if rng.random() < 0.08 else rng.uniform(0.0, 0.01)
    fired = _feed(det, 5.0, 12.0, 0.4, jitter)
    assert fired is not None
    assert fired - 5.0 <= 2.5


def test_single_sample_rule_is_reset_by_jitter_when_smoothing_is_off():
    rng = random.Random(1)
    det = StallDetector(smoothing_s=0.0)
    jitter = lambda t: 0.04 if rng.random() < 0.08 else 0.005
    assert _feed(det, 0.0, 12.0, 0.4, jitter) is None


def test_real_motion_never_triggers():
    det = StallDetector()
    slow_wobble = lambda t: 0.06 + 0.05 * math.sin(3.0 * t)  # slow, uneven, always moving on average
    assert _feed(det, 0.0, 60.0, 0.4, slow_wobble) is None


def test_brief_pause_shorter_than_duration_does_not_trigger():
    det = StallDetector()
    speed = lambda t: 0.0 if 3.0 <= t < 4.5 else 0.3
    assert _feed(det, 0.0, 10.0, 0.4, speed) is None


def test_no_command_means_no_trigger():
    det = StallDetector()
    assert _feed(det, 0.0, 10.0, 0.0, lambda t: 0.0) is None


def test_from_config_reads_smoothing_and_defaults():
    assert StallDetector.from_config({}).smoothing_s == 0.3
    assert StallDetector.from_config({"smoothing_s": 0.0}).smoothing_s == 0.0
    assert StallDetector.from_config({"smoothing_s": 0.5}).smoothing_s == 0.5


def test_wording_is_unchanged():
    assert MESSAGE == "Possible robot stall"
    assert "The cause is not determined." in EXPLANATION
