"""Task 1.7: checkpoint selection and restore in a fresh process."""
import os
import shutil

import numpy as np
import pytest

from spikes.batch1a import original_process as op
from spikes.batch1a.restore import restore_in_fresh_process, select_replay_start
from spikes.batch1a.run_sim import FIXTURE
from spikes.batch1a.save import load

N = 1500  # 3.0 s, checkpoints at steps 0, 500, 1000, 1500 (dt 0.002, interval 1.0 s)


@pytest.fixture(scope="module")
def killed_recording(tmp_path_factory):
    out = tmp_path_factory.mktemp("killed")
    assert op.run_and_sigkill(out, N) == -9  # original process is gone before restore
    return out


@pytest.fixture(scope="module")
def exited_recording(tmp_path_factory):
    out = tmp_path_factory.mktemp("exited")
    assert op.run_and_exit_normally(out, N) == 0
    return out


@pytest.mark.parametrize("trigger,window,exp_step,fallback", [
    (1500, 2.0, 500, False),    # trigger time 3.0 - 2.0 = 1.0: exactly on a boundary
    (1000, 2.0, 0, False),      # 2.0 - 2.0 = 0.0: boundary at step 0
    (1001, 2.0, 0, False),      # just after: 0.002 -> still step 0
    (1250, 1.0, 500, False),    # 2.5 - 1.0 = 1.5: latest <= 1.5 is 1.0
    (1500, 1.0, 1000, False),   # boundary 2.0 exactly
    (1499, 1.0, 500, False),    # just before boundary 2.0 -> 1.0
    (1501 - 1, 20.0, 0, True),  # run shorter than the window
    (400, 2.0, 0, True),        # trigger earlier than window start
])
def test_selection(exited_recording, trigger, window, exp_step, fallback):
    meta, _ = load(exited_recording)
    sel = select_replay_start(meta, trigger, window)
    assert sel.step == exp_step
    assert sel.fallback_to_step_0 == fallback
    dt = meta["timestep"]
    t_trig = trigger * dt
    if not sel.fallback_to_step_0:
        assert sel.sim_time <= t_trig - window + 1e-9
    later = [c for c in meta["checkpoints"] if c["step"] > sel.step]
    assert all(c["sim_time"] > t_trig - window + 1e-9 for c in later)


def test_selection_rejects_bad_trigger(exited_recording):
    meta, _ = load(exited_recording)
    with pytest.raises(ValueError):
        select_replay_start(meta, N + 1, 1.0)


@pytest.mark.parametrize("rec_fixture", ["killed_recording", "exited_recording"])
def test_restore_equals_saved_checkpoint(request, rec_fixture):
    rec = request.getfixturevalue(rec_fixture)
    meta, arrays = load(rec)
    sel = select_replay_start(meta, 1500, 1.0)  # step 1000: non-zero start checkpoint
    assert sel.step == 1000
    res = restore_in_fresh_process(rec, sel)
    assert res.ok, res.error
    assert res.child_pid != os.getpid() and not res.stepped_before_restore
    assert np.array_equal(res.state, arrays[sel.array])
    assert res.step == 1000
    assert res.sim_time == meta["checkpoints"][2]["sim_time"]


def test_restore_step0_fallback(exited_recording):
    meta, arrays = load(exited_recording)
    sel = select_replay_start(meta, N, 20.0)
    res = restore_in_fresh_process(exited_recording, sel)
    assert res.ok, res.error
    assert res.step == 0 and sel.fallback_to_step_0
    assert np.array_equal(res.state, arrays["checkpoint_0"])


def test_model_hash_mismatch_is_error(exited_recording, tmp_path):
    altered = tmp_path / "tiny_diffdrive.xml"
    altered.write_text(FIXTURE.read_text() + "\n<!-- changed -->\n")
    meta, _ = load(exited_recording)
    res = restore_in_fresh_process(exited_recording, select_replay_start(meta, N, 1.0),
                                   model_path=altered)
    assert not res.ok and "hash mismatch" in res.error
    assert res.state is None
    # identical copy under another name still restores
    same = tmp_path / "copy.xml"
    shutil.copy(FIXTURE, same)
    assert restore_in_fresh_process(exited_recording, select_replay_start(meta, N, 1.0),
                                    model_path=same).ok
