"""Run the NAVTRACE local service: python -m navtrace [--port N]."""

from __future__ import annotations

import argparse

from navtrace.app.server import DEFAULT_PORT, HOST, run


def main() -> None:
    parser = argparse.ArgumentParser(prog="navtrace")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    args = parser.parse_args()
    run(HOST, args.port)


if __name__ == "__main__":
    main()
