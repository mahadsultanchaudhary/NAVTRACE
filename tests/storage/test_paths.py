from pathlib import Path

from navtrace.storage.paths import resolve_paths


def test_xdg_data_home_respected(tmp_path: Path) -> None:
    xdg = tmp_path / "xdg"
    p = resolve_paths({"XDG_DATA_HOME": str(xdg)}, tmp_path / "home")
    assert p.data_root == xdg / "navtrace"
    assert p.settings_file == xdg / "navtrace" / "settings.json"
    assert p.projects_dir == xdg / "navtrace" / "projects"
    assert p.incidents_dir == xdg / "navtrace" / "incidents"


def test_default_uses_injected_home(tmp_path: Path) -> None:
    home = tmp_path / "home"
    p = resolve_paths({}, home)
    assert p.data_root == home / ".local" / "share" / "navtrace"
    assert p.exports_dir == home / "navtrace-exports"


def test_relative_or_empty_xdg_ignored(tmp_path: Path) -> None:
    home = tmp_path / "home"
    expected = home / ".local" / "share" / "navtrace"
    assert resolve_paths({"XDG_DATA_HOME": ""}, home).data_root == expected
    assert resolve_paths({"XDG_DATA_HOME": "relative/dir"}, home).data_root == expected


def test_overrides_win(tmp_path: Path) -> None:
    root, exp = tmp_path / "r", tmp_path / "e"
    p = resolve_paths({"XDG_DATA_HOME": str(tmp_path / "x")}, tmp_path / "h", root, exp)
    assert (p.data_root, p.exports_dir) == (root, exp)


def test_resolve_creates_nothing(tmp_path: Path) -> None:
    resolve_paths({}, tmp_path / "home")
    assert list(tmp_path.iterdir()) == []
