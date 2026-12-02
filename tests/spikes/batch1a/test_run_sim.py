"""Task 1.2: stepping, time advance, finite measurements, motion and wall blocking."""
import numpy as np
import pytest

from spikes.batch1a.run_sim import forward_ctrl, load_model, run

N = 500  # 1.0 s


def test_step_count_and_time_advance():
    model = load_model()
    r = run(N)
    assert r.sim_time.shape == (N,)
    assert r.base_pos.shape == (N, 3)
    assert r.joint_qpos.shape == (N, 2)
    assert r.ctrl.shape == (N, 2)
    assert np.allclose(r.sim_time, model.opt.timestep * np.arange(1, N + 1))


def test_measurements_finite():
    r = run(N)
    for a in (r.sim_time, r.base_pos, r.base_yaw, r.base_lin_vel, r.joint_qpos, r.joint_qvel):
        assert np.all(np.isfinite(a))


def test_moves_forward_under_forward_command():
    r = run(N)
    assert r.base_pos[-1, 0] - 0.0 > 0.3
    assert abs(r.base_pos[-1, 1]) < 0.05
    assert abs(r.base_yaw[-1]) < 0.05


def test_zero_command_stays_put():
    r = run(250, np.zeros((250, 2)))
    assert abs(r.base_pos[-1, 0]) < 0.01


def test_blocked_by_wall_when_driven_long_enough():
    n = 2000  # 4 s, enough to reach the wall at x=2 (face at 1.95)
    r = run(n)
    x = r.base_pos[:, 0]
    assert x.max() < 1.95  # never passes through the wall
    assert x.max() > 1.5   # but did get close to it
    # stalled at the end: negligible planar speed
    assert np.hypot(*r.base_lin_vel[-1, :2]) < 0.05
    assert abs(x[-1] - x[-250]) < 0.02


def test_wrong_ctrl_shape_rejected():
    with pytest.raises(ValueError):
        run(10, forward_ctrl(9))
