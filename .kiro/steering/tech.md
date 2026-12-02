---
inclusion: always
---

# NAVTRACE Technology

Full design: #[[file:.kiro/specs/navtrace/design.md]]

## Stack

| Concern | Choice |
| --- | --- |
| Language | Python 3 with type hints |
| Physics | Official `mujoco` bindings, one pinned version stored in every incident. The exact version is pending user approval; do not write a version number into any file before then |
| State capture | `mj_getState` / `mj_setState` with `mjSTATE_INTEGRATION` |
| URDF actuators | Added to the in-memory `MjSpec`; originals and managed copies never modified |
| Service | FastAPI + uvicorn on `127.0.0.1` only, no auth |
| Frontend | Plain HTML/CSS/vanilla JS, 2D top-down canvas; Plotly.js optional, vendored locally, never a CDN |
| XML safety | `defusedxml` pre-parse rejects DTD and external entities |
| Storage | JSON metadata + NumPy `.npz`; packages are `.zip`; SHA-256 hashes |

## Architecture (approved 1 Dec 2026)

- Main_Process: FastAPI service, flight recorder, rolling buffer, detectors, incident store.
- Simulation_Worker: separate `spawn` process, steps MuJoCo, never writes to disk.
- Worker messages: TELEMETRY, STATE_CHECKPOINT, CONTROL_INPUT (one per step), RUN_STATUS, WORKER_EXIT. Each has run id, per-type Sequence_Number (from 0) and Step_Index. Queues are `multiprocessing.Queue`, bounded in messages (not rows): telemetry drops the newest message and records a Gap; checkpoint and control queues never drop, the worker stalls. Gaps in control or checkpoints inside a retained window make the incident Partial and replay Unavailable. `last_step_received` is the boundary of known evidence after a crash; there is no "tail Gap".
- Worker death without WORKER_EXIT: Critical Runtime_Error_Event, Partial incident from evidence already in the main process.
- Restart: finalise any open capture as Partial ("Restart"), close the old run Terminated, new run id, empty buffer.
- One run and one replay at a time. The optional 3D viewer is never on the recording path.

## Replay rules

- Start from the latest checkpoint at or before (trigger time minus nominal pre-event window), else step 0. Never restore from trigger-time state only.
- Record controls at every step; replay applies them in order in a fresh process that recompiles the stored model.
- Motion comes from stepped physics only. Replay is tolerance-checked reproduction.
- Step_Index: state k is after k steps; control row k is applied at state k and produces state k+1; measurement row k is state k.
- Replay never rejects a MuJoCo version, OS or CPU mismatch up front (the Batch 1A spike did). It attempts replay if the stored model compiles and `mj_stateSize` (`mjSTATE_INTEGRATION`) equals the stored checkpoint length; otherwise Replay unavailable with the reason.
- Comparator outcomes: Matched, Different, "Environment differs — comparison only", Replay unavailable. Matched or Different only in a Same_Environment (version, OS, CPU architecture all equal).
- Replay_Tolerances: position 1e-6 m; joint angle 1e-6 rad; yaw 1e-6 rad by wrapped difference into (-pi, pi]; linear and angular velocity 1e-5; sim time 1e-9 s. The 0.01 m / 0.01 rad idea is withdrawn.

## Data locations

- `~/.local/share/navtrace/` (respects `XDG_DATA_HOME`), exports `~/navtrace-exports/`, both configurable (paths pending approval). Tests use temporary directories.

## Target machine

Linux Mint, i5 7th gen, 8 GB RAM, SSD. Proposals pending approval: memory under 1.5 GB, rolling buffer about 100 MB, controls respond within 500 ms.

## Dependencies and environment

- Approved: `mujoco`, `numpy`, `fastapi`, `uvicorn`, `defusedxml`, `pytest`, `httpx` (tests only). Optional: Hypothesis, Plotly.js (local file).
- Batch 1A (accepted) and 1B (next, the only approved batch) use only `mujoco`, `numpy`, `pytest`. Anything else needs a question to the user first.
- Tests write only inside the project: pytest basetemp `.tmp/pytest`, `.tmp/.gitkeep` tracked, rest of `.tmp/` in `.gitignore`. No Git repo is initialised yet.
- Nothing is installed until the user approves the first implementation batch; explain each install and show the exact command first.
- The virtual environment is `.venv/` inside the NAVTRACE project directory. Install only with `.venv/bin/python -m pip install --no-cache-dir --disable-pip-version-check ...` so nothing goes to global site-packages or `~/.cache/pip`.
- Record resolved packages in `requirements-batch1a.lock.txt` at the project root.
- Any other dependency needs explicit user approval. No database, LLM, plugin system, ROS 2, Gazebo, Podman, pip-audit, Trivy or GitHub Actions.
