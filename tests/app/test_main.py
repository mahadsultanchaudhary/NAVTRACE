from __future__ import annotations

import sys
from pathlib import Path

import pytest

from navtrace import __main__ as entry
from navtrace.storage.settings import DEFAULT_PORT, Settings, save_settings


def _run(monkeypatch: pytest.MonkeyPatch, argv: list[str]) -> list[tuple[str, int]]:
    calls: list[tuple[str, int]] = []
    monkeypatch.setattr(entry, "run", lambda host, port: calls.append((host, port)))
    monkeypatch.setattr(sys, "argv", ["navtrace", *argv])
    entry.main()
    return calls


def test_port_from_settings_and_override(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("XDG_DATA_HOME", str(tmp_path))
    assert _run(monkeypatch, []) == [("127.0.0.1", DEFAULT_PORT)]
    save_settings(tmp_path / "navtrace", Settings(port=9000))
    assert _run(monkeypatch, []) == [("127.0.0.1", 9000)]
    assert _run(monkeypatch, ["--port", "9100"]) == [("127.0.0.1", 9100)]


@pytest.mark.parametrize("bad", ["0", "99999", "abc"])
def test_port_out_of_range_rejected(bad: str, monkeypatch: pytest.MonkeyPatch) -> None:
    with pytest.raises(SystemExit):
        _run(monkeypatch, ["--port", bad])
