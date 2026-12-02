import pytest
from fastapi.testclient import TestClient

from navtrace.app.server import HOST, create_app, run


def test_index_has_five_areas() -> None:
    body = TestClient(create_app()).get("/").text
    for name in ["Projects", "Simulation Lab", "Live Monitor", "Incidents", "Settings"]:
        assert name in body


def test_host_constant_and_refusal() -> None:
    assert HOST == "127.0.0.1"
    with pytest.raises(ValueError):
        run("0.0.0.0", 1)
