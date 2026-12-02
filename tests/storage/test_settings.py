from pathlib import Path

from navtrace.storage.settings import DEFAULT_PORT, Settings, load_settings, save_settings


def test_missing_file_gives_defaults(tmp_path: Path) -> None:
    r = load_settings(tmp_path)
    assert r.ok and r.reason is None
    assert r.settings == Settings()
    assert r.settings.host == "127.0.0.1"
    assert r.settings.port == DEFAULT_PORT
    assert list(tmp_path.iterdir()) == []


def test_round_trip(tmp_path: Path) -> None:
    s = Settings(data_root=tmp_path / "d", exports_dir=tmp_path / "e", port=9000)
    root = tmp_path / "root"
    path = save_settings(root, s)
    assert path == root / "settings.json"
    r = load_settings(root)
    assert r.ok and r.settings == s


def test_invalid_json_is_data(tmp_path: Path) -> None:
    (tmp_path / "settings.json").write_text("{not json", encoding="utf-8")
    r = load_settings(tmp_path)
    assert not r.ok and r.reason
    assert r.settings == Settings()


def test_non_object_and_bad_fields(tmp_path: Path) -> None:
    f = tmp_path / "settings.json"
    f.write_text("[1]", encoding="utf-8")
    assert not load_settings(tmp_path).ok
    for body, field in [
        ('{"port": 0}', "port"),
        ('{"port": "80"}', "port"),
        ('{"port": true}', "port"),
        ('{"data_root": 5}', "data_root"),
        ('{"exports_dir": ""}', "exports_dir"),
        ('{"data_root": "rel/dir"}', "data_root"),
        ('{"exports_dir": "rel"}', "exports_dir"),
    ]:
        f.write_text(body, encoding="utf-8")
        r = load_settings(tmp_path)
        assert not r.ok and r.field == field


def test_host_not_configurable(tmp_path: Path) -> None:
    (tmp_path / "settings.json").write_text('{"host": "0.0.0.0"}', encoding="utf-8")
    assert load_settings(tmp_path).settings.host == "127.0.0.1"


def test_save_is_atomic_and_leaves_no_temp(tmp_path: Path) -> None:
    save_settings(tmp_path, Settings(port=9001))
    assert [p.name for p in tmp_path.iterdir()] == ["settings.json"]


def test_default_port_single_source() -> None:
    from navtrace.app import server

    assert server.DEFAULT_PORT == DEFAULT_PORT
