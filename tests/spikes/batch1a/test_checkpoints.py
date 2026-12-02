"""Task 1.3: integration-state checkpoints."""
import mujoco
import numpy as np
import pytest
from spikes.batch1a.checkpoints import SIG, interval_steps, run_with_checkpoints
from spikes.batch1a.run_sim import load_model


def test_count_for_known_length():
    cps = run_with_checkpoints(1500)  # 3.0 s at 1.0 s interval: 0, 1, 2, 3 s
    assert [c.step for c in cps] == [0, 500, 1000, 1500]


def test_partial_interval_not_checkpointed_and_param():
    assert len(run_with_checkpoints(1200)) == 3
    assert [c.step for c in run_with_checkpoints(1000, interval_s=0.5)] == [0, 250, 500, 750, 1000]


def test_vector_size_and_finite():
    model = load_model()
    for c in run_with_checkpoints(600, model=model):
        assert c.state.shape == (mujoco.mj_stateSize(model, SIG),)
        assert np.all(np.isfinite(c.state))


def test_step0_present_and_times_consistent():
    model = load_model()
    cps = run_with_checkpoints(1000, model=model)
    assert cps[0].step == 0 and cps[0].sim_time == 0.0
    for c in cps:
        assert c.sim_time == pytest.approx(c.step * model.opt.timestep)
    assert [c.step for c in cps] == sorted({c.step for c in cps})


def test_invalid_interval():
    with pytest.raises(ValueError):
        interval_steps(load_model(), 0.0)
