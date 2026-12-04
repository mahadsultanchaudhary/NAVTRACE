<div align="center">

# NAVTRACE

**A dashcam for MuJoCo simulations: watch a run, save the evidence when something goes wrong, and replay it after the process has ended.**

[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)
[![Python 3.12](https://img.shields.io/badge/python-3.12-3776AB)](https://www.python.org/)
[![MuJoCo](https://img.shields.io/badge/MuJoCo-3.17.0-orange)](https://mujoco.org/)
[![tests: 1198 passed](https://img.shields.io/badge/tests-1198%20passed-brightgreen)](#running-the-tests)

[The problem](#the-problem) ·
[See it work](#see-it-work) ·
[How it works](#how-it-works) ·
[Replay](#replay-you-can-trust-and-what-it-does-not-claim) ·
[Quick start](#quick-start-for-judges) ·
[Built with Kiro](#built-with-kiro)

<img src="docs/images/02-live-monitor.png" alt="NAVTRACE Live Monitor showing the robot stopped at a barrier in the Blocked corridor incident" width="860">

</div>

## Table of contents

- [The problem](#the-problem)
- [What NAVTRACE does](#what-navtrace-does)
- [See it work](#see-it-work)
- [How it works](#how-it-works)
- [Replay you can trust, and what it does not claim](#replay-you-can-trust-and-what-it-does-not-claim)
- [Features](#features)
- [Quick start for judges](#quick-start-for-judges)
- [Built with Kiro](#built-with-kiro)
- [Safety and limits](#safety-and-limits)
- [Project layout](#project-layout)
- [Running the tests](#running-the-tests)
- [License](#license)

## The problem

A simulated robot stalls, drifts or tips over, and by the time you notice, the run is over and the state that led to it is gone. Screen recordings and charts show what happened but cannot be stepped again. Re-running the simulation by hand may not reach the same moment.

## What NAVTRACE does

NAVTRACE is a local companion tool for robotics developers. It is not a replacement for MuJoCo or a debugger. It works like a dashcam:

1. **Watch.** A MuJoCo simulation runs in a separate worker process. The main process receives telemetry, physics checkpoints and every control input, and keeps a rolling buffer.
2. **Detect.** Detector_A ("Possible robot stall") reports commanded motion with no measured motion. That is an observed condition. The cause is not determined.
3. **Preserve.** When Detector_A triggers at Critical severity, NAVTRACE saves one incident: a description (JSON), the numbers (NumPy `.npz`), a physics checkpoint from before the event, every control row, and a copy of the model files with hashes.
4. **Replay.** After the original process has ended, a new process compiles the stored model, restores the checkpoint, steps the recorded controls and compares the result with the record.

## See it work

The five screenshots below follow one session, from import to replay.

| | | |
|:--:|:--:|:--:|
| <a href="docs/images/01-welcome-import.png"><img src="docs/images/01-welcome-import.png" alt="Welcome page with the model import panel" width="280"></a><br>**1. Welcome and import** | <a href="docs/images/02-live-monitor.png"><img src="docs/images/02-live-monitor.png" alt="Live Monitor during the Blocked corridor incident run" width="280"></a><br>**2. Live Monitor** | <a href="docs/images/03-incident.png"><img src="docs/images/03-incident.png" alt="Saved incident page for the Detector_A stall event" width="280"></a><br>**3. Incident saved** |
| <a href="docs/images/04-replay-matched.png"><img src="docs/images/04-replay-matched.png" alt="Replay result table showing a Matched outcome with differences and tolerances" width="280"></a><br>**4. Replay result** | <a href="docs/images/05-robust-map.png"><img src="docs/images/05-robust-map.png" alt="Live Monitor map for the Robust navigation example" width="280"></a><br>**5. Robust navigation example** | |

## How it works

### Architecture

```mermaid
flowchart LR
    UI["Browser UI<br/>vanilla HTML and JS"]
    subgraph MAIN["FastAPI main process (127.0.0.1)"]
        REC["Flight Recorder<br/>rolling buffer"]
        DET["Detector_A"]
        STORE["Incident store<br/>JSON and npz"]
        REC --> DET
        DET -->|"trigger"| STORE
    end
    WORKER["Simulation_Worker<br/>spawn process, MuJoCo"]
    REPLAY["Replay_Process<br/>fresh spawn process"]

    UI <-->|"HTTP API"| MAIN
    WORKER -->|"TELEMETRY"| REC
    WORKER -->|"STATE_CHECKPOINT"| REC
    WORKER -->|"CONTROL_INPUT"| REC
    WORKER -->|"RUN_STATUS"| MAIN
    WORKER -->|"WORKER_EXIT"| MAIN
    MAIN -->|"start and commands"| WORKER
    STORE -->|"incident folder path"| REPLAY
    REPLAY -->|"replay result"| MAIN
```

The main process starts the worker and the replay process with `multiprocessing` using the `spawn` start method. The worker sends the five message types over bounded queues. When the telemetry queue is full, the newest telemetry message is dropped and a gap is recorded. Telemetry gaps do not affect replay, because replay uses the checkpoint and the control rows.

### One incident, end to end

```mermaid
sequenceDiagram
    participant U as Browser
    participant M as Main process
    participant W as Simulation_Worker
    participant R as Replay_Process
    U->>M: start run (Blocked corridor incident)
    M->>W: spawn worker
    W-->>M: TELEMETRY, STATE_CHECKPOINT, CONTROL_INPUT
    M->>M: rolling buffer, Detector_A on each telemetry row
    Note over M: Detector_A triggers (Critical): open capture from the checkpoint before the event
    W-->>M: more rows during the post-event window
    M->>M: write incident (JSON and npz)
    W-->>M: RUN_STATUS, WORKER_EXIT
    Note over W: worker process has ended
    U->>M: Replay from saved checkpoint
    M->>R: spawn fresh process with the incident folder path
    R->>R: compile stored model, restore checkpoint, step recorded controls
    R-->>M: replayed measurements
    M->>M: compare with record, save replay_result.json
    M-->>U: Matched, Different, Environment differs, or Replay unavailable
```

### Step_Index convention

State `k` is the state after `k` steps. Control row `k` is applied at state `k` and produces state `k+1`. Measurement row `k` is state `k`.

## Replay you can trust, and what it does not claim

Replay is a **tolerance-checked reproduction**. It is not bit-identical replay, and NAVTRACE makes no claim across other MuJoCo versions, CPUs or operating systems.

### The four outcomes

| Outcome | When it appears |
|:--|:--|
| **Matched** | The MuJoCo version, operating system and CPU architecture equal the record, and every compared signal is within tolerance. |
| **Different** | Same environment as the record, but at least one signal is outside tolerance. |
| **Environment differs — comparison only** | The MuJoCo version, operating system or CPU architecture differs from the record. The numbers are compared and shown, but nothing is claimed as verified. |
| **Replay unavailable** | The replay could not run: the stored model does not compile, the state size does not match the stored checkpoint, files are missing, or the replay process ended without a result. |

Replay does not reject a MuJoCo version mismatch up front. It runs if the stored model compiles and the state size matches the checkpoint.

### Tolerances

| Signal | Tolerance |
|:--|--:|
| Position | 1e-6 m |
| Joint angle | 1e-6 rad |
| Yaw (wrapped difference) | 1e-6 rad |
| Linear and angular velocity | 1e-5 |
| Simulation time | 1e-9 s |

## Features

| Built | Planned (not built in this version) |
|:--|:--|
| Built-in examples: Nominal navigation, Robust navigation, Blocked corridor incident | Detector_B (contact) and Detector_C (instability) |
| Simulation_Worker in a separate spawn process, with a differential-drive control profile | Incident grouping and recovery rules |
| Rolling buffer in the main process (telemetry, checkpoints, every control row) | Portable incident export and package import |
| Detector_A "Possible robot stall" with 0.3 s smoothing | Running imported models beyond the supported subset |
| Incident capture to JSON and `.npz`, with a copy of the model files and hashes | Heartbeat for hung workers (no heartbeat code exists) |
| Partial incidents when the worker dies | Actuator test and Passive control profiles that run |
| Replay in a fresh process with the four outcomes and the tolerances above | A full incident library |
| Import of MJCF and URDF with basic validation, binary STL and OBJ meshes | Most property tests (only path confinement and forbidden content have them) |
| Browser folder and file upload | |
| Imported-model runs for the supported subset (see [Safety and limits](#safety-and-limits)) | |
| Pages: Projects, Simulation Lab, Live Monitor, Incidents, Settings | |

Waypoints and detector thresholds for the examples are placeholders. They have been checked only by the runs described in this README.

## Quick start for judges

> [!NOTE]
> This section is a placeholder and will be replaced with a tested walkthrough.

Needs Python 3.12 and a Linux machine (developed on Linux Mint).

```bash
python3 -m venv .venv
.venv/bin/python -m pip install --no-cache-dir -r requirements-batch4.lock.txt
.venv/bin/python -m navtrace
```

Open <http://127.0.0.1:8765> in a browser. The service listens on 127.0.0.1 only and has no login.

## Built with Kiro

NAVTRACE was built with Kiro. The Kiro files are committed in this repository:

| Kiro file | Location |
|:--|:--|
| Spec | [`.kiro/specs/navtrace/`](.kiro/specs/navtrace/): [requirements](.kiro/specs/navtrace/requirements.md), [design](.kiro/specs/navtrace/design.md), [tasks](.kiro/specs/navtrace/tasks.md) |
| Steering | [`.kiro/steering/`](.kiro/steering/): [product](.kiro/steering/product.md), [tech](.kiro/steering/tech.md), [conventions](.kiro/steering/conventions.md), [decisions](.kiro/steering/decisions.md) |
| Hook | [`.kiro/hooks/wording-rules-on-save.json`](.kiro/hooks/wording-rules-on-save.json) |

- **Spec-driven build.** The requirements, design and task list in `.kiro/specs/navtrace/` define the work. Tasks were done in small batches, each ending in a checkpoint that runs the tests and reports known limitations.
- **Steering for fixed context.** `product.md`, `tech.md` and `conventions.md` give every session the product scope, the technology choices and the coding and testing rules.
- **A checkpoint decision log.** `decisions.md` records each user decision with its checkpoint, for example the replay tolerances (Checkpoint 2), the URDF subset and the binary-only mesh formats (Checkpoint 4), and the scope cut for this vertical slice. It also lists removed requirements that must not return and known limitations per batch.
- **Wording rules as guardrails.** `decisions.md` fixes how the product may describe itself (basic validation, observed condition, tolerance-checked reproduction, named supported subset).
- **A hook that enforces the wording.** On save of a `.py`, `.js` or `.html` file under `navtrace/`, the hook asks the agent to check user-facing text against those rules and fix violations.
- **Honest task state.** `tasks.md` opens with a release scope block, and a box is ticked only if the code exists and a test covers it.

## Safety and limits

> [!WARNING]
> Import checks are **basic validation only**. They do not make a hostile file safe. Import models only from sources you trust.

- Nothing imported is executed. NAVTRACE copies accepted files into its own storage and never changes your originals.
- The server process compiles an imported model itself before the worker starts, so a model that crashes the MuJoCo compiler can stop the server.
- The service listens on 127.0.0.1 only. The Host/Origin check is not authentication, and any local program can call the API.
- Evidence comes from one machine and tiny models. No cross-platform or general-model claim is made.
- **Supported subset for running imported projects:** an MJCF model with its own velocity actuators on two wheel joints, or a URDF with two driven wheels about the base y axis (NAVTRACE adds the actuators to a derived copy after you confirm the joints). The base body needs a free joint. Meshes must be binary STL or OBJ. Textures are not supported.
- This was checked with the tiny test fixtures and small variants only. NAVTRACE does not claim that arbitrary MJCF or URDF models run.
- The controller has no obstacle sensing and no path planning.
- The Live Monitor draws the robot as a top-down shape sized for the example robot (0.30 m by 0.20 m). For an imported project it is a schematic marker, not to scale.
- A detector reports an observed condition. It does not determine a cause.

<details>
<summary>More detail on imported runs and Detector_A</summary>

- On the Project page, "Run options" takes waypoints (x, y), maximum linear and angular speed and a maximum duration. The initial heading is 0 and defaults come from your saved wheel setup. The run uses the managed copy, the differential-drive profile and the incident example's Detector_A thresholds.
- A model without a floor, or one whose base falls more than 1 m, ends Failed with a readable message.
- Detector_A thresholds are placeholders: command 0.05 m/s, movement 0.02 m/s, duration 2 s, smoothing 0.3 s. Measured speed is the mean over the last 0.3 s (`smoothing_s`), so contact jitter does not reset the stall timer.
- If the worker dies, the incident is saved from the evidence already received, marked Partial, and it still replays up to the last step received.
- The Settings page shows the data folder, port, MuJoCo version, operating system, CPU, replay tolerances, Detector_A thresholds, import limits and queue bounds.

</details>

## Project layout

```text
navtrace/
  app/         FastAPI server, routes, Host/Origin guard, static UI (HTML, JS, CSS)
  sim/         worker process, run manager, message protocol, session
  recorder/    rolling buffer and incident capture
  detectors/   Detector_A (stall)
  replay/      replay process and comparator
  incidents/   incident store
  importer/    preflight, limits, XML checks, URDF actuators, uploads
  projects/    managed projects and run options
  examples/    the three built-in examples
  control/     differential-drive profile
  storage/     data paths and settings
tests/         pytest suite
.kiro/         spec, steering and hook
```

## Running the tests

```bash
.venv/bin/python -m pytest -q            # all tests
.venv/bin/python -m pytest -q -m slow    # slow tests
```

The last full run: 1198 passed. The full suite takes several minutes. Tests write only inside the project (`.tmp/pytest`) and never touch your real data directory.

## License

Apache License 2.0. See [`LICENSE`](LICENSE).
