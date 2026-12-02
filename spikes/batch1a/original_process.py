"""Task 1.6: run the recording in a child process (spawn) and end that process.

Variant (a): the child saves, writes the `done` marker and exits normally (exit code 0).
Variant (b): the child saves, writes the `done` marker and then waits; the parent sees
the marker and kills the child with SIGKILL (exit code -9).

The `done` marker is written after save() returns, via a temporary file and an atomic
rename, so its presence means recording.npz and metadata.json are complete on disk.
Both functions return only after the child has exited and been joined.
"""
from __future__ import annotations
import multiprocessing as mp
import os
import signal
import time
from pathlib import Path
from spikes.batch1a.save import record, save

DONE_MARKER = "done"


def _write_done(out_dir: Path) -> None:
    tmp = out_dir / "done.tmp"
    tmp.write_text("saved\n")
    os.replace(tmp, out_dir / DONE_MARKER)


def _child(out_dir: str, n_steps: int, wait_for_kill: bool) -> None:
    out = Path(out_dir)
    save(record(n_steps), out)
    _write_done(out)  # only after both files are fully written
    if wait_for_kill:
        while True:  # parent will SIGKILL this process
            time.sleep(0.05)


def _spawn(out_dir: Path, n_steps: int, wait_for_kill: bool):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    marker = out_dir / DONE_MARKER
    if marker.exists():
        marker.unlink()
    proc = mp.get_context("spawn").Process(
        target=_child, args=(str(out_dir), n_steps, wait_for_kill))
    proc.start()
    return proc, marker


def run_and_exit_normally(out_dir: Path, n_steps: int = 1500, timeout: float = 120.0) -> int:
    """Child records, saves, exits by itself. Returns its exit code (0)."""
    proc, _ = _spawn(out_dir, n_steps, wait_for_kill=False)
    proc.join(timeout)
    if proc.is_alive():
        proc.kill()
        proc.join()
        raise TimeoutError("child did not finish in time")
    return proc.exitcode


def run_and_sigkill(out_dir: Path, n_steps: int = 1500, timeout: float = 120.0) -> int:
    """Child records and saves; after the `done` marker appears the parent sends
    SIGKILL. Returns the exit code (-9)."""
    proc, marker = _spawn(out_dir, n_steps, wait_for_kill=True)
    deadline = time.monotonic() + timeout
    while not marker.exists():
        if not proc.is_alive():
            proc.join()
            raise RuntimeError(f"child exited early with code {proc.exitcode}")
        if time.monotonic() > deadline:
            proc.kill()
            proc.join()
            raise TimeoutError("child did not signal done in time")
        time.sleep(0.02)
    os.kill(proc.pid, signal.SIGKILL)
    proc.join(10)
    if proc.is_alive():
        raise RuntimeError("child still alive after SIGKILL")
    return proc.exitcode
