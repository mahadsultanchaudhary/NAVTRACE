import numpy as np
import mujoco
from spikes.batch1a.controls import (assert_no_other_inputs, other_input_arrays,
                                      record_controls)
from spikes.batch1a.run_sim import load_model, run

N = 200


def test_one_row_per_step_contiguous_indices():
    rec = record_controls(N)
    assert rec.ctrl.shape[0] == N and len(rec.step_index) == N
    assert np.array_equal(rec.step_index, np.arange(N))
    assert np.all(np.diff(rec.step_index) == 1)


def test_rows_equal_applied_ctrl():
    seq = np.random.default_rng(0).uniform(-5, 5, (N, 2))
    rec = record_controls(N, seq)
    assert np.array_equal(rec.ctrl, seq)
    assert np.array_equal(rec.ctrl, run(N, seq).ctrl)


def test_fixture_uses_no_other_inputs():
    model = load_model()
    assert model.nmocap == 0
    rec = record_controls(N)
    assert rec.other_inputs == {}
    assert_no_other_inputs(rec)


def test_other_input_is_detected():
    model = load_model()
    data = mujoco.MjData(model)
    assert other_input_arrays(model, data) == {}
    data.xfrc_applied[1, 0] = 1.0
    assert "xfrc_applied" in other_input_arrays(model, data)
