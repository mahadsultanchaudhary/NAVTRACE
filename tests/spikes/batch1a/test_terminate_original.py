"""Task 1.6: the original process has exited before any restore would start."""
import os
import signal
from pathlib import Path
import pytest
from spikes.batch1a import original_process as op
from spikes.batch1a.save import load

N = 1500


def _pid_gone(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return True
    return False


def _check_files(out: Path):
    assert (out / op.DONE_MARKER).exists()
    meta, arr = load(out)
    assert meta["n_steps"] == N
    assert arr["measurements"].shape == (N + 1, 12)
    assert arr["ctrl"].shape == (N, 2)
    assert arr["ctrl_step_index"].shape == (N,)
    assert "checkpoint_0" in arr and len(meta["checkpoints"]) == 1 + N // 500


def test_normal_exit(tmp_path, monkeypatch):
    seen = {}
    real = op._spawn

    def spy(*a, **k):
        proc, marker = real(*a, **k)
        seen["proc"] = proc
        return proc, marker
    monkeypatch.setattr(op, "_spawn", spy)
    code = op.run_and_exit_normally(tmp_path / "a", N)
    proc = seen["proc"]
    assert code == 0
    assert not proc.is_alive() and proc.exitcode == 0
    assert _pid_gone(proc.pid)
    assert proc.pid != os.getpid()
    _check_files(tmp_path / "a")


def test_sigkill_exit(tmp_path, monkeypatch):
    seen = {}
    real = op._spawn

    def spy(*a, **k):
        proc, marker = real(*a, **k)
        seen["proc"] = proc
        return proc, marker
    monkeypatch.setattr(op, "_spawn", spy)
    code = op.run_and_sigkill(tmp_path / "b", N)
    proc = seen["proc"]
    assert code == -signal.SIGKILL == -9
    assert not proc.is_alive() and proc.exitcode == -9
    assert _pid_gone(proc.pid)
    _check_files(tmp_path / "b")
