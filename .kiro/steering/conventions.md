---
inclusion: always
---

# NAVTRACE Coding and Testing Conventions

## Layout

```
navtrace/
  core/        types, hashing
  storage/     paths, settings
  sim/         model loader, stepper, telemetry, protocol, receiver, worker, supervisor, status
  examples/    built-in models (.xml) and configs (.json)
  importer/    filetypes, paths, xml_safety, limits, compile, inspector, urdf_actuators, preflight
  projects/    project manager (managed storage)
  control/     diff_drive, actuator_test, passive, goal
  recorder/    rolling buffer, capture
  detectors/   stall, contact, instability, events, grouping, engine
  incidents/   model, store, library
  replay/      engine, comparator
  export/      exporter, package_importer
  app/         FastAPI server, routes_*.py, static/
spikes/        batch1a/ and batch1b/ prototypes with notes files
tests/         mirrors navtrace/; acceptance/, perf/, fixtures/
```

## Code

- Full type hints; dataclasses and enums for records and statuses.
- Small, single-purpose modules; keep MuJoCo calls out of pure logic so it can be tested without physics.
- Validation results are data (reasons, field names), not bare exceptions.
- User-facing errors are readable; raw MuJoCo messages and stack traces are secondary detail.
- Read imported files as bytes or text only. Never execute, import or load them.
- Work on the managed copy of imported models, never the original file.
- No broad refactors unrelated to the current task.

## Tests

- Single run only: `pytest -q`; slow tests: `pytest -q -m slow`. Never watch mode.
- Property tests use pytest: parametrised examples plus seeded random cases (at least 100, seed printed on failure), tagged `# Feature: navtrace, Property <n>: <text>`. Hypothesis is optional; no required test may depend on it.
- Required, never skipped: Batch 1A tests (including the retained-window checkpoint test), replay-after-process-exit, Phase 4 acceptance, import and package safety.
- Tests use `tmp_path`; never touch the real data directory or user files.
- Project-local test output: pytest basetemp is `.tmp/pytest`; `.tmp/.gitkeep` is tracked and `.gitignore` ignores the rest of `.tmp/` (no Git repo is initialised yet). Nothing is written outside the project directory.
- Comparator tests use the approved tolerances (position 1e-6 m, joint angle and yaw 1e-6 rad, velocities 1e-5, time 1e-9 s) and wrapped yaw difference, and cover all four outcomes using synthetic environment records.
- Replay code must not reject a MuJoCo version mismatch up front; it replays if the model compiles and the state size matches, else Replay unavailable.
- Step_Index: control row k is applied at state k and produces state k+1.
- Use synthetic telemetry for detector, buffer, receiver and comparator tests; real MuJoCo for integration tests.

## Working in batches

- Order: Batch 1A (accepted), then 1B (the only approved next batch; mujoco, numpy, pytest only), then user review of results and decisions, then Batches 2 onward in `tasks.md` order.
- Batch 1B investigations stay independent, never claim general URDF or mesh compatibility from one fixture (include failure cases), and the memory, pacing and crash measurements (3.4 to 3.6) run alone on the laptop.
- Do not start recorder, capture or replay work before Batch 1A passes and the user reviews it. If replay misses tolerance, stop and ask.
- After each batch: run tests, report changed files, results and limitations. Stop if core tests fail.
- Install nothing before the user approves the first implementation batch. Show the exact install command and get approval before running it.
- Nothing outside the NAVTRACE project directory is written by tests or tooling. The only exception is the user-approved virtual environment `.venv/`, which is itself inside the project directory. No pip cache, no global site-packages (`--no-cache-dir`).
- Never delete or overwrite user work or the developer's original model files.
