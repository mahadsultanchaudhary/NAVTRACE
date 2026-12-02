"""Run the NAVTRACE local service: python -m navtrace [--port N]."""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

from navtrace.app.server import HOST, run
from navtrace.storage.paths import default_data_root
from navtrace.storage.settings import load_settings


def _port(text: str) -> int:
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"invalid port: {text!r}") from None
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("port must be from 1 to 65535")
    return value


def main() -> None:
    parser = argparse.ArgumentParser(prog="navtrace")
    parser.add_argument("--port", type=_port, default=None, help="overrides settings.json")
    args = parser.parse_args()
    port = args.port
    if port is None:
        loaded = load_settings(default_data_root(os.environ, Path.home()))
        if not loaded.ok:
            print(f"navtrace: ignoring settings.json: {loaded.reason}", file=sys.stderr)
        port = loaded.settings.port
    run(HOST, port)


if __name__ == "__main__":
    main()
