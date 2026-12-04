# Implementation Plan: NAVTRACE

## Release scope

**v0.1 implements a vertical slice, not the full plan below.**

Built and tested in v0.1: built-in example runs and imported-model runs with the differential-drive profile; a simulation worker process; a rolling buffer in the main process; Detector_A ("Possible robot stall"); incident capture to JSON and `.npz`; replay in a fresh process with the four comparison outcomes and the approved tolerances (tolerance-checked reproduction); import preflight with basic validation; browser folder upload; the Projects, Simulation Lab, Live Monitor, Incidents and System Info pages.

Planned and not built in v0.1: Detector_B and Detector_C; incident grouping and recovery; portable incident export and package import; the full property-test suite (only path confinement and forbidden content have property tests); a heartbeat for hung workers (no heartbeat code exists); Actuator_Test and Passive control profiles that run; and the modules `goal.py`, `telemetry.py`, `run_config.py`, `receiver.py`, `supervisor.py`, `status.py`, `detectors/events.py`, `detectors/grouping.py`, `incidents/model.py`, `incidents/library.py`, `export/exporter.py` and `export/package_importer.py`.

Checkbox rule: a box is ticked only if the code is implemented and a test covers it. Items that exist in code but lack the tests or module layout the task names stay unticked and say so. Groups 11 to 27 are partly built, and each sub-task is marked "planned, not built in v0.1" or "partly built in v0.1". Checkpoints are review steps and keep their earlier state.

## Overview

NAVTRACE is built in Python in small, tested batches that follow the brief's build order. The old Batch 0 is split into Batch 1A (the essential replay prototype) and Batch 1B (separate feasibility investigations). Batch 1A must pass, and the user must review it, before any recorder, incident capture or replay feature is implemented (Requirement 36.1). If Batch 1A fails to show matching replay within tolerance, work stops and the user decides (Requirement 36.8). Every batch ends with a checkpoint: run the batch's tests in single-run mode (`pytest -q`), report changed files, results and known limitations, and do not continue if core tests fail.

**Status after Checkpoint 2 (1 December 2026).** Batch 1A is ACCEPTED (tasks 1.x and 2 complete). Replay feasibility is established only on the tested machine and the tiny model, and no cross-platform or general-model claim is made (Requirement 36.10). Only Batch 1B is approved next. Recorder, capture and replay implementation does not start until the user approves it after the Batch 1B report (Requirement 36.11). Batch 1B uses only `mujoco`, `numpy` and `pytest`; any other dependency needs a question to the user first.

Values marked with an OQ number are proposals in requirements.md that the user has not approved. Tasks use the proposed default and keep it configurable.

### Dependencies per batch (Approved_Dependencies only)

Nothing is installed until the user approves the first implementation batch (Requirement 35.6). Before each install, the agent states what is installed and why, shows the exact command, and waits for approval. Use the project virtual environment `.venv/` inside the NAVTRACE project directory and install with `.venv/bin/python -m pip install --no-cache-dir --disable-pip-version-check`, so nothing is written to global site-packages or `~/.cache/pip`. The MuJoCo version is awaiting user approval and is not named in this plan.

### Confirmed decisions reflected in these tasks (1 December 2026)

- Ten Simulation_Statuses, including Timed Out (OQ-24 confirmed at Checkpoint 4). Timed Out is reached only by a Differential_Drive Run that hits its limit before the goal, is not Failed, and never alters Incidents captured independently.
- Restart saves any in-progress capture as Partial with reason "Restart", closes the old Run as Terminated and starts a new run id.
- Grouping: during an active window all capture-enabled triggers join the active Incident. After the window a Genuinely_Different_Detector may open a new Incident even while a contributor is Recovering. A contributor still needs the Recovery_Hold.
- Robust example: hand-placed waypoints, genuine obstacle navigation, collision detection on, no obstacle sensing or planning.
- Replay_Tolerances (OQ-19, resolved): position 1e-6 m; joint angle 1e-6 rad; yaw 1e-6 rad using the WRAPPED angular difference; linear and angular velocity 1e-5 (m/s, rad/s); simulation time 1e-9 s. The earlier 0.01 m / 0.01 rad idea for another machine or version is withdrawn.
- Four Comparison_Results: Matched, Different, "Environment differs — comparison only", Replay unavailable. Matched and Different only in a Same_Environment (MuJoCo version, OS and CPU architecture all equal the record). A differing environment never yields Matched or Different and never claims verification.
- The production Replay_Process does NOT reject a MuJoCo version mismatch up front (the Batch 1A spike did). It attempts replay if the stored model compiles and the `mj_stateSize` for `mjSTATE_INTEGRATION` equals the stored Checkpoint length; otherwise the result is Replay unavailable with the reason.
- Step_Index convention: state k is the state after k steps; control row k is applied at state k and produces state k+1; measurement row k describes state k.
- Tests write only inside the project, with pytest basetemp `.tmp/pytest`; `.tmp/.gitkeep` is tracked and `.gitignore` ignores the rest of `.tmp/`. No Git repository is initialised yet, so the ignore rule takes effect when Git is initialised (Requirements 35.8, 35.9).

| Batch | Dependencies |
| --- | --- |
| 1A | `mujoco` (the physics engine and state API under test), `numpy` (arrays and `.npz` recordings), `pytest` (test runner). Nothing else. No Hypothesis, FastAPI, uvicorn, defusedxml or httpx in 1A. |
| 1B | Same three as 1A (`mujoco`, `numpy`, `pytest`). Nothing else without asking the user first. |
| 2 (foundation) | Adds `fastapi` (local service), `uvicorn` (serves it on 127.0.0.1), `httpx` (test only, API test client). |
| 4 (import) | Adds `defusedxml` (rejects DTD and external entities before MuJoCo compiles). |
| 6 (live UI) | Plotly.js is optional, vendored as a local file, never from a CDN. |
| Any batch | Hypothesis is optional and only through task 5.5, which needs explicit user approval. |

Property tests use pytest: parametrised fixed examples plus seeded random cases (standard library `random.Random(seed)`, at least 100 cases, seed printed on failure). Each carries the tag comment `# Feature: navtrace, Property <n>: <text>`.

Excluded throughout: ROS 2, Nav2, Gazebo, Podman, container hardening, pip-audit, Trivy, GitHub Actions, any database, any LLM, any plugin system, and execution of any imported script, binary, shared library or controller code.

## Tasks

- [x] 1. Batch 1A: essential replay prototype (pytest, mujoco, numpy only)
  - [x] 1.1 Pin the MuJoCo version and create the minimal skeleton with a tiny MJCF model
    - State the dependencies and one-line reasons (`mujoco`: physics and state API; `numpy`: arrays and `.npz`; `pytest`: tests), then install them only after the user approves this batch
    - The exact MuJoCo version is still awaiting user approval. Propose one version to the user, wait for approval, and only then pin it; no version number is written to any file before that
    - The project virtual environment lives in `.venv/` inside the NAVTRACE project directory. Install packages with `.venv/bin/python -m pip install --no-cache-dir --disable-pip-version-check ...` so nothing is written to the user's global site-packages or `~/.cache/pip`
    - Show the exact install command to the user and obtain approval before running it
    - Record the resolved package list in `requirements-batch1a.lock.txt` at the project root
    - Create `pyproject.toml` (pin the approved MuJoCo version, pytest config), `navtrace/__init__.py`, `spikes/batch1a/`, `tests/spikes/batch1a/`, `tests/fixtures/models/tiny_diffdrive.xml` (two velocity-actuated wheels, a floor, a blocking wall, fixed timestep and integrator)
    - Test: the installed version equals the pinned version, the environment is under `.venv/`, `requirements-batch1a.lock.txt` exists, and the fixture compiles
    - _Requirements: 36.2, 36.5, 36.9, 35.6_

  - [x] 1.2 Load the model and step it
    - `spikes/batch1a/run_sim.py`: load the fixture, step N steps with a scripted control sequence, return base pose and joint measurements per step
    - Test: step count, time advance and finite measurements
    - _Requirements: 36.2_

  - [x] 1.3 Capture integration-state checkpoints at an interval
    - `spikes/batch1a/checkpoints.py`: `mj_getState` with `mjSTATE_INTEGRATION` at step 0 and every 1.0 s of simulated time (OQ-7 proposal), each with step and time
    - Test: checkpoint count, vector size equals `mj_stateSize`, step 0 present
    - _Requirements: 32.1, 36.2_

  - [x] 1.4 Record the control input at every step
    - `spikes/batch1a/controls.py`: one `ctrl` row per physics step with its Step_Index; record any other applied input (`mocap`, `xfrc_applied`) if the fixture uses it, otherwise assert none is used
    - Test: exactly one row per step, no step missing
    - _Requirements: 29.6, 32.2, 36.2_

  - [x] 1.5 Save the recording to disk as JSON and `.npz`
    - `spikes/batch1a/save.py`: metadata JSON (MuJoCo version, timestep, integrator, model hash, platform, checkpoint index) and `recording.npz` (measurements, per-step controls, checkpoints)
    - Test: files load back with equal arrays value-for-value
    - _Requirements: 26.1, 28.8, 36.2_

  - [x] 1.6 Terminate the original process
    - Run tasks 1.2 to 1.5 in a child process that exits normally after saving; a second variant kills it with SIGKILL after saving
    - Test: the original process has exited (exit code or signal observed) before any restore starts
    - _Requirements: 23.1, 36.3_

  - [x] 1.7 Restore the checkpoint preceding the retained window in a fresh process
    - `spikes/batch1a/restore.py`, started with `spawn` in a new process that never stepped the simulation: load files, recompile, `mj_setState` with `mjSTATE_INTEGRATION`
    - Test: restored state equals the saved checkpoint value-for-value
    - _Requirements: 21.1, 21.2, 36.3_

  - [x] 1.8 Replay the recorded controls in order
    - `spikes/batch1a/replay.py`: from the restored checkpoint step, apply the recorded `ctrl` once per step in order and emit measurements from stepped physics only
    - Test: replay produces one measurement per step and uses no recorded measurement as input
    - _Requirements: 21.3, 21.4, 36.3_

  - [x] 1.9 Compare original and replayed measurements
    - `spikes/batch1a/compare.py`: per signal, maximum absolute difference, RMS difference and first step beyond tolerance, using the OQ-19 same-machine tolerances (1e-6 m, 1e-6 rad)
    - Test: identical inputs give Matched; a perturbed control gives Different and names the signal
    - _Requirements: 22.1, 22.2, 22.3, 22.4, 36.3_

  - [x] 1.10 Write the required retained-window test
    - `tests/spikes/batch1a/test_retained_window_replay.py` (required, never skipped): run past a chosen trigger step, pick the Replay_Start_Checkpoint as the latest checkpoint at or before (trigger time minus 20 s nominal window), or step 0 if the run is shorter; save, kill the original process, restore in a fresh process, replay to the end of the post-event period, assert Matched
    - Also assert the retained pre-event duration exceeds the nominal window by less than one checkpoint interval, and that a trigger-time-only restore is not used as the reproduction
    - **Property 18: Replay from a fresh process reproduces the record**
    - **Validates: Requirements 21.2, 21.3, 21.12, 23.2, 32.3, 32.4, 32.5, 36.3**

  - [x] 1.11 Report numerical drift and limitations in `spikes/batch1a/BATCH1A_NOTES.md`
    - Pinned MuJoCo version, platform (OS, CPU, Python, NumPy), maximum and RMS drift per signal, a checkpoint-without-warm-start variant, a later-checkpoint variant, whether any input other than `ctrl` was needed, proposed Replay_Tolerances (OQ-19) and limitations found
    - _Requirements: 36.4, 36.5, 36.7_

- [x] 2. Checkpoint: Batch 1A review
  - Run `pytest -q`; report changed files, measured drift and limitations
  - Stop and ask the user to review `spikes/batch1a/BATCH1A_NOTES.md`. If replay exceeds tolerance, ask for a decision before any further implementation (Requirement 36.8). Do not start Batch 1B or later batches without the user's go-ahead.
  - Ensure all tests pass, ask the user if questions arise.

- [x] 3. Batch 1B: separate feasibility investigations (mujoco, numpy, pytest only)
  - [x] 3.1 Investigate representative URDF import
    - `spikes/batch1b/urdf_import.py` and `tests/fixtures/models/tiny_diffdrive.urdf` with meshes; confirm it compiles with zero actuators and lists links and joints
    - Test in `tests/spikes/batch1b/test_urdf_import.py`
    - Independent of the other Batch 1B investigations (no shared state, no required order)
    - Do not claim general URDF compatibility from a single fixture: report the exact supported cases and the failures, and include negative cases (missing mesh, bad joint, unsupported element)
    - _Requirements: 33.1, 36.6 (OQ-1)_

  - [x] 3.2 Investigate STL and OBJ support
    - Tiny STL and OBJ fixtures with relative paths inside a project directory, plus a `package://` case; record which load with the pinned version and which give clear errors
    - Test in `tests/spikes/batch1b/test_mesh_loading.py`
    - Independent of the other Batch 1B investigations
    - Do not claim general mesh compatibility from a single fixture: report exactly which STL, OBJ and path cases load and which fail, and include negative cases (corrupt mesh, missing file, path outside the project directory, unsupported format)
    - _Requirements: 7.5, 7.9, 36.6 (OQ-2)_

  - [x] 3.3 Investigate in-memory actuator addition through MjSpec
    - `spikes/batch1b/urdf_actuators.py`: with developer-chosen left and right wheel joints and given radius, separation and limits, add two velocity actuators to the in-memory spec, recompile, drive it, write the derived MJCF string, recompile that
    - Test in `tests/spikes/batch1b/test_urdf_actuators.py`: the derived model behaves like the in-memory model, a failed recompile is reported, and the original URDF bytes are unchanged
    - Independent of the other Batch 1B investigations
    - Do not claim general URDF compatibility from one fixture: report the exact cases that worked and those that failed, and include negative cases (non-hinge joint, unknown joint name, invalid limits, recompile failure)
    - _Requirements: 33.2, 33.3, 33.4, 33.5, 33.6, 33.7, 36.6 (OQ-1)_

  - [x] 3.4 Measure rolling-buffer memory
    - `spikes/batch1b/buffer_memory.py`: 20 s of telemetry at 50 Hz, per-step controls and 1 s checkpoints for the tiny model and one model near the OQ-13 complexity limit
    - Test in `tests/spikes/batch1b/test_buffer_memory.py` against the 100 MB proposal
    - Independent of the other Batch 1B investigations
    - Report actual measurements on this laptop: resident memory (RSS) when idle, with the simulation running, while recording, and during an incident capture, plus the behaviour when the buffer limit is reached (what is discarded, whether the retention rule holds)
    - Run this measurement alone, with no other heavy process running, so that the numbers are valid
    - _Requirements: 17.1, 17.2, 36.6 (OQ-7)_

  - [x] 3.5 Measure recording overhead and real-time pacing
    - `spikes/batch1b/pacing.py`: worker process with bounded queues streaming CONTROL_INPUT, TELEMETRY and checkpoints to a consumer; report real-time factor per 5 s interval and any stall time
    - Test in `tests/spikes/batch1b/test_pacing.py`, marked `slow`
    - Independent of the other Batch 1B investigations
    - Report actual measurements on this laptop: recording overhead (as-fast rate with and without recording), real-time factor, RSS at idle, simulation and recording, queue stall time, and what happens when a queue bound is reached
    - Run this measurement alone, with no other heavy process running, so that the timings are valid
    - _Requirements: 13.3, 27.3, 29.3, 36.6 (OQ-8)_

  - [x] 3.6 Investigate worker-crash evidence preservation
    - `spikes/batch1b/worker_crash.py`: kill the worker with SIGKILL and with an abnormal exit mid-run; the main process keeps its buffer, drains queues, records exit code or signal, detects sequence and step gaps and the missing exit message, and measures tail loss
    - Test in `tests/spikes/batch1b/test_worker_crash.py`
    - Independent of the other Batch 1B investigations
    - Also terminate the worker DURING an ACTIVE capture (inside the post-event window) and report what is saved: Partial status, last received step, no post-event evidence beyond what arrived, and whether replay is available up to that step
    - Run this measurement alone, with no other heavy process running, so that tail-loss numbers are valid
    - _Requirements: 29.7, 29.8, 29.11, 30.1, 30.2, 30.3, 36.6 (OQ-17)_

  - [x] 3.7 Record results in `spikes/batch1b/BATCH1B_NOTES.md`
    - For each investigation: result, measured values, unresolved limitations, consequence for design and affected OQ numbers; proposed values for queue bounds, telemetry rate, checkpoint interval, buffer bound and heartbeat timeout
    - _Requirements: 36.7_

- [x] 4. Checkpoint: Batch 1B review and user decisions
  - Checkpoint 4 decisions D1 to D10 are recorded in the specification files (requirements.md, design.md, this file) and in `.kiro/steering/decisions.md`. The text below is kept as the original checkpoint scope; Batch 2 is not approved or started.
  - Run `pytest -q` and `pytest -q -m slow`; report changed files, results and limitations
  - STOP for user review of the Batch 1B results (`spikes/batch1b/BATCH1B_NOTES.md`). Do not start Batch 2 or any recorder, capture or replay work until the user approves it (Requirement 36.11). Install nothing.
  - Stop and ask the user to decide: the URDF fallback if actuator addition was not demonstrated (Requirement 33.11, options F1 to F3), supported mesh formats and `package://` rule (OQ-2), and the placeholders for queue bounds, telemetry rate, checkpoint interval, buffer bound and heartbeat timeout (OQ-7, OQ-8). Update affected tasks before continuing.
  - Ensure all tests pass, ask the user if questions arise.

- [x] 5. Batch 2: repository foundation and app shell (adds fastapi, uvicorn, httpx test-only)
  - [x] 5.1 Define core types and hashing in `navtrace/core/`
    - `types.py`: enums SimulationStatus (ten values: Ready, Validating, Compiling, Running, Paused, Capturing incident, Completed, Timed Out, Failed, Terminated), Severity, CaptureStatus, ReplayAvailability, ComparisonResult; dataclasses RunConfiguration, TelemetryRecord, StateSnapshot, TriggerRecord
    - `hashing.py`: SHA-256 returning `sha256:`-prefixed strings
    - Tests in `tests/core/` (including that exactly ten statuses exist)
    - _Requirements: 14.1, 14.7, 14.8, 18.1, 28.8_

  - [x] 5.2 Implement data paths and settings in `navtrace/storage/`
    - Default data root `~/.local/share/navtrace/` (respecting `XDG_DATA_HOME`), exports `~/navtrace-exports/`, configurable (OQ-11); tests use `tmp_path` only
    - _Requirements: 27.1, 28.7_

  - [x] 5.3 Create the FastAPI app shell bound to 127.0.0.1
    - State why `fastapi`, `uvicorn` and `httpx` (tests only) are needed, install after approval
    - `navtrace/app/server.py`, `navtrace/__main__.py`, static `index.html`, `app.css`, `app.js` with Projects, Simulation Lab, Live Monitor, Incidents and System Info areas
    - _Requirements: 1.5, 28.1, 28.2_

  - [x] 5.4 Write app shell tests in `tests/app/test_shell.py`
    - pytest basetemp is `.tmp/pytest`, `.tmp/.gitkeep` exists, `.gitignore` ignores the rest of `.tmp/`, and tests write nothing outside the project directory (Git is not initialised yet)
    - Host is `127.0.0.1`; `/` lists the five areas; no external URL in static files; no Podman, pip-audit, Trivy or GitHub Actions files; declared dependencies are within the Approved_Dependencies
    - _Requirements: 1.5, 28.1, 28.2, 35.1, 35.2, 35.7_

  - [ ]* 5.5 Optional: install Hypothesis
    - Only if the user explicitly approves: explain what it is and why it is optional, install it, and make no required test depend on it
    - _Requirements: 35.4_

- [x] 6. Checkpoint: foundation
  - Run `pytest -q`; report changed files and limitations; do not proceed if core tests fail.
  - Ensure all tests pass, ask the user if questions arise.

- [x] 7. Batch 3: model loading and three built-in examples
  - [x] 7.1 Implement model loading in `navtrace/sim/model_loader.py`
    - Compile from a path or MJCF string; return model identity (name, Model_Hash, Asset_Hashes, MuJoCo version)
    - _Requirements: 6.4, 18.1, 28.8_

  - [x] 7.2 Author built-in example models and configurations in `navtrace/examples/`
    - Shared `diffdrive_robot.xml`; `nominal.xml`, `robust.xml` (narrow passages, tight turns), `incident.xml` (blocked corridor)
    - Collision enabled between the robot and every obstacle geom, including in the robust example
    - Robust example: significant obstacles are avoided through hand-placed waypoints only; minor contact below the Detector_B threshold is allowed; no obstacle sensing or planning is configured
    - `nominal.json`, `robust.json`, `incident.json`: waypoints, wheel radius and separation, speed limits, default Run_Configuration, detector profile (Detector_A Critical for the incident example), fixed seed or declared no randomness, documented expected outcome
    - _Requirements: 2.1, 3.1, 3.2, 3.5, 3.6, 3.7, 4.1, 5.1_

  - [x] 7.3 Implement the example registry in `navtrace/examples/registry.py`
    - _Requirements: 1.2, 6.1_

  - [x] 7.4 Write example model tests in `tests/examples/test_example_models.py`
    - Each example compiles; exactly three are listed; every robot and obstacle geom pair can collide; configs declare a seed or no randomness; the robust config has hand-placed waypoints and no obstacle-sensing or planning setting
    - _Requirements: 2.1, 3.1, 3.2, 3.6, 3.7, 4.1, 5.1_

- [x] 8. Checkpoint: models and examples
  - Run `pytest -q`; report changed files and limitations; do not proceed if core tests fail.
  - Ensure all tests pass, ask the user if questions arise.

- [x] 9. Batch 4: import, validation and managed storage (adds defusedxml)
  - [x] 9.1 Implement the file-type allowlist in `navtrace/importer/filetypes.py`
    - `.xml` is MJCF, `.urdf` is URDF; mesh formats: binary STL and OBJ only, ASCII STL rejected with a NAVTRACE message, every `package://`, `file://` and `http://` URI rejected (D2, P1), plus NAVTRACE mesh preflight (path confinement, extension against content, size and mesh count); reject MJZ, scripts (extension and shebang), executables and shared libraries (extension and magic bytes), unsupported asset formats, each with a reason; read bytes only
    - _Requirements: 7.2, 7.3, 7.5, 7.6, 7.8, 7.9, 7.10_

  - [x] 9.2 Implement path confinement in `navtrace/importer/paths.py`
    - `os.path.realpath` within the Project_Directory; reject absolute paths, parent traversal and escaping symlinks recording link and target; `package://` rule per the user's decision on OQ-2
    - _Requirements: 8.1, 8.2, 8.3, 8.4_

  - [x] 9.3 Implement XML safety and include discovery in `navtrace/importer/xml_safety.py`
    - State why `defusedxml` is needed, install after approval
    - Reject DTD and external entities before MuJoCo compiles; detect plugin declarations; discover assets and includes with depth tracking
    - _Requirements: 7.4, 7.7, 8.5_

  - [x] 9.4 Implement Import_Limits in `navtrace/importer/limits.py`
    - OQ-13 defaults, configurable; report limit value, measured value and result
    - _Requirements: 8.6_

  - [x] 9.5 Write import safety example tests in `tests/importer/test_import_safety.py` (required)
    - Cases: `.py`, `.sh`, ELF, `.so`, `.dll`, `.dylib`, MJZ main file, plugin declaration, DTD, external entity, entity-expansion payload, absolute path, `../` traversal, escaping symlink, unsupported mesh format; each rejected with a reason
    - Monkeypatch `subprocess`, `os.system`, `ctypes.CDLL` and dynamic import to assert nothing executes
    - _Requirements: 7.6, 7.7, 7.8, 7.9, 7.10, 8.1, 8.2, 8.3, 8.4, 8.5_

  - [x] 9.6 Write property test for path confinement in `tests/importer/test_prop_path_confinement.py` (required)
    - **Property 3: Path confinement**
    - **Validates: Requirements 8.1, 8.2, 8.3, 8.4**

  - [x] 9.7 Write property test for forbidden content in `tests/importer/test_prop_forbidden_content.py` (required)
    - **Property 4: Forbidden content is rejected**
    - **Validates: Requirements 7.6, 7.7, 7.8, 7.10, 8.5**

  - [ ]* 9.8 Write property test for import limits in `tests/importer/test_prop_import_limits.py` (planned, not built in v0.1)
    - **Property 5: Import-limit enforcement**
    - **Validates: Requirements 8.6**

  - [x] 9.9 Implement compilation in `navtrace/importer/compile.py`
    - Compile MJCF and URDF; translate MuJoCo errors into readable text naming file, element or line and a next step, raw message as secondary detail; internal errors keep the stack trace as secondary detail
    - _Requirements: 9.1, 9.2, 9.3, 9.4_

  - [x] 9.10 Implement the Model_Inspector in `navtrace/importer/inspector.py`
    - List bodies, joints, actuators, sensors; propose candidate wheel joints as suggestions needing confirmation; report when Differential_Drive_Profile is unavailable and offer the other profiles; list base-body candidates (OQ-3)
    - _Requirements: 11.1, 11.2, 11.3, 11.4, 33.10_

  - [x] 9.11 Implement the URDF wheel-actuator workflow in `navtrace/importer/urdf_actuators.py`
    - Checkpoint 4 decision D1 (option U1): build as designed. Offer Differential_Drive only when the compatibility gate passes, otherwise Passive only with reasons; state the supported subset ("two driven wheels about the base y axis"); Euler integrator, default `kv` 0.2, reject `kv * dt / wheel_inertia` of 1 or more (D5); store mesh files with the derived model and add the URDF fields to the incident metadata
    - Require confirmed left and right wheel joints, wheel radius, wheel separation and actuator limits; add actuators to the in-memory MjSpec; recompile and validate; store the derived MJCF; record added actuators, joints and limits in the Project; leave the original URDF and the managed copy unmodified; offer only Passive_Profile until validation succeeds
    - _Requirements: 33.1, 33.2, 33.3, 33.4, 33.5, 33.6, 33.7, 33.8, 33.9, 33.11, 33.12, 33.13_

  - [x] 9.12 Implement the preflight orchestrator in `navtrace/importer/preflight.py`
    - Stages: allowlist, paths, XML safety, forbidden scan, limits, compile, inspect; build the report with counts, lists, limit status, `ready_to_simulate` and the trust warning; never use "sandboxed", "isolated" or "secure" for import
    - Known limitation from Run A (not wired yet): `discover` enforces only file size (when `limits` is passed) and include depth. The file count, total size and mesh count limits, `check_all` and `classify_asset` are not called from `discover`, so preflight must call them and must always pass `limits` to `discover`. Body, joint, geometry and actuator counts need the compile step (9.9).
    - Texture formats `.png` and `.jpg` are rejected as unsupported assets in Run A (clear reason, code `unsupported_asset_format`). Revisit after Run B (see decisions.md).
    - _Requirements: 9.1, 9.2, 10.1, 10.2, 10.3, 10.4, 10.5, 10.6, 10.7_

  - [x] 9.13 Implement managed storage and the Project_Manager in `navtrace/projects/manager.py`
    - `create_from_example`, `create_from_import` (only when ready; copy the main model file and every accepted asset into managed storage), `list`, `reopen`, `remove(incidents="keep"|"delete")`; Runs, replays and reports use the managed copy; Original_Files keep content, permissions and modification time; keep managed copies needed by retained Incidents
    - _Requirements: 6.1, 6.2, 6.3, 6.4, 6.5, 6.6, 28.9, 28.10, 28.11, 28.12_
    - Note (Run B part 1): `run_preflight(main_file, project_dir, staging_dir, limits)` needs a `staging_dir` that is empty or new and outside the project directory. MuJoCo compiles only the staged copy; reuse or re-copy it when creating the managed copy.

  - [x] 9.14 Add project and import API routes and UI
    - `navtrace/app/routes_projects.py`; static `projects.js`; Welcome screen import action, example cards, recent projects, preflight view with trust warning, project removal prompt, and the URDF wheel-confirmation screen (suggested joints, confirm left and right, enter radius, separation and limits, show validation result)
    - _Requirements: 1.1, 1.2, 1.3, 6.4, 6.6, 10.6, 11.4, 33.4, 33.5, 33.10_
    - Note (Run B part 1): the first state-changing routes added here must include the Host/Origin check listed under the Batch 2 known limitations in decisions.md. `run_preflight` needs a `staging_dir` (empty or new, outside the project directory).
    - Note (Run B part 2, done): Host/Origin guard is in `navtrace/app/guard.py`. The wheel confirmation screen serves URDF (NAVTRACE adds actuators) and MJCF (the model's own velocity actuators on the confirmed joints; no injection; control limits read from those actuators). Browser testing found MJCF projects never reached the compatibility gate, so differential drive stayed withheld with a wrong reason; fixed and covered by tests and mutation checks.
    - Browser folder upload instead of typing a path: approved 3 Dec 2026 as task 9.17 (option A, per-file raw PUT, no new dependency). Original proposal kept below.
      - Goal: pick a model folder in the browser (`<input type="file" webkitdirectory multiple>`), keep the typed-path import as a second option on the same panel.
      - No new dependency. `python-multipart` is not installed and FastAPI needs it for multipart forms, so this design avoids multipart. Option A (recommended): one request per file with a raw body. `POST /api/uploads` returns an `upload_id`; `PUT /api/uploads/{upload_id}/file?path=<relative path>` sends the file bytes (`application/octet-stream`); `POST /api/uploads/{upload_id}/preflight` runs the existing preflight on the uploaded folder. Option B: JSON with base64 content (about 33 percent larger, whole file in memory). Option C: multipart with `python-multipart` (needs your approval as a dependency). The existing Host/Origin guard already covers PUT.
      - Relative paths are treated like path confinement: take the browser's relative path, drop the top folder name, then reject an empty path, an absolute path, a backslash, a NUL or control character, a `.` or `..` segment, a drive prefix, a segment over 255 bytes, a path over 1024 bytes, and a case-insensitive duplicate. Files are written with `O_CREAT|O_EXCL|O_NOFOLLOW` as regular files only, so no symlink can exist in the upload folder, and the resolved path must lie inside `data_root/uploads/<upload_id>/`. The upload id is a server-issued 32-character hex token, as for imports.
      - Limits are enforced while streaming, from the existing Import_Limits (50 MiB per file, 200 MiB total, 500 files by default): the `Content-Length` header is checked first and the stream is cut off at the limit, then the partial file is deleted.
      - After upload the existing preflight runs with the upload folder as the project folder, so path confinement, the allowlist, XML safety and limits are unchanged. The managed copy is made from the staged copy as today. The upload folder is deleted after create, discard or a one-hour expiry (cleaned at start-up and on each new upload).
      - Original files: the browser reads the user's files and never changes them; the server only holds a temporary copy. Permissions and modification time of the originals are not sent, so there is nothing to preserve.
      - Known limits of the browser approach: the browser decides what the folder contains and follows symlinks itself; very large folders need many requests; `webkitdirectory` is supported by Firefox and Chromium-based browsers.
      - Tests planned: path sanitising table (each rejection above), two uploads cannot write outside their folder, limit cut-off deletes the partial file, foreign Origin and Host rejected, typed-path import still works, originals unchanged, no file left after discard. Mutation checks: sanitiser removed, limit check removed, `O_NOFOLLOW` removed, Origin check removed.
      - Questions for you: (1) Option A, or do you prefer to approve `python-multipart` (option C)? (2) Is the one-hour expiry and the 200 MiB total acceptable? (3) Should the upload be a new task 9.17 inside Batch 4, or a later batch?

  - [ ]* 9.15 Write property test for the compatibility gate in `tests/importer/test_prop_diffdrive_gate.py` (planned, not built in v0.1)
    - **Property 22: Differential-drive compatibility gate**
    - **Validates: Requirements 33.3, 33.4, 33.5, 33.6, 33.7, 33.9, 11.3**

  - [x] 9.16 Write import and project integration tests in `tests/importer/test_import_integration.py` and `tests/projects/test_manager.py`
    - Valid MJCF and URDF fixtures import; compile errors are readable; preflight fields populated; imported files copied to managed storage and used for later steps; originals byte-identical with unchanged permissions and modification time; project removal and reopen behave as specified; API smoke tests
    - _Requirements: 6.3, 6.5, 9.3, 10.1, 10.2, 10.3, 10.4, 10.5, 28.9, 28.10, 28.11, 28.12_

  - [x] 9.17 Browser folder upload (addition to task 9; implemented, tested in `tests/importer/test_uploads.py` and `tests/app/test_upload_routes.py`)
    - `navtrace/importer/uploads.py`, upload routes in `routes_projects.py`, folder picker in `projects.js`; the typed-path import stays as a second option
    - One request per file with a raw body (no multipart, no new dependency). The browser sends file contents, not the original location. Relative paths are sanitised like path confinement; files are created as regular files only under `data_root/uploads/<id>/`; Import_Limits apply while streaming; the folder is removed after create, discard, a not-ready result, or expiry (one hour, configurable, pending); the existing preflight reads the uploaded folder; rejected files are listed with reasons
    - Tests: `tests/importer/test_uploads.py`, `tests/app/test_upload_routes.py` (Host/Origin guard on every new route)
    - _Requirements: 7.2, 7.3, 8.1, 8.2, 8.3, 8.4, 8.6, 10.6, 28.1, 28.9, 28.10, 28.11_

- [x] 10. Checkpoint: import and validation
  - Run `pytest -q`; report changed files and limitations. Import safety tests (9.5, 9.6, 9.7) must pass before continuing.
  - Ensure all tests pass, ask the user if questions arise.

- [ ] 11. Batch 5: control profiles and goal completion (partly built in v0.1 as a vertical slice; sub-tasks marked individually)
  - [ ] 11.1 Implement the profile protocol, Actuator_Test_Profile and Passive_Profile in `navtrace/control/` (planned, not built in v0.1)
    - `base.py` (`validate` returning invalid field names, `compute_ctrl`, `goal_state`), `actuator_test.py`, `passive.py`; no mechanism to load an external controller
    - _Requirements: 12.4, 12.5, 12.6, 12.7_

  - [ ] 11.2 Implement the Differential_Drive_Profile and Waypoint_Follower in `navtrace/control/diff_drive.py` (partly built in v0.1, left unticked: `navtrace/control/diff_drive.py` exists, no dedicated `tests/control/` tests)
    - Left and right wheel mapping; validate positive radius, separation, speeds and at least one waypoint; clamp linear and angular speed; no obstacle sensing, obstacle map or path planning (OQ-22 resolved)
    - _Requirements: 12.1, 12.2, 12.3, 12.6, 3.7_

  - [ ]* 11.3 Write property test for command limits in `tests/control/test_prop_command_limits.py` (planned, not built in v0.1)
    - **Property 6: Control commands stay within limits**
    - **Validates: Requirements 12.3, 12.4**

  - [ ] 11.4 Implement goal completion in `navtrace/control/goal.py` (planned, not built in v0.1)
    - Differential drive completes when the base stays within Goal_Tolerance (default 0.15 m) of the final waypoint for the Dwell_Period (default 1.0 s), both configurable; otherwise a Timeout_Event (Warning) is flagged when the limit is reached first and the Run is reported as Timed Out (neither Completed nor Failed); actuator test and passive complete at the configured duration or step count, never raise a Timeout_Event and never end Timed Out; passive is never a navigation failure
    - _Requirements: 34.1, 34.2, 34.3, 34.4, 34.5, 34.6, 34.7, 16.6, 14.7, 14.9_

  - [ ]* 11.5 Write property test for goal completion in `tests/control/test_prop_goal_completion.py` (planned, not built in v0.1)
    - **Property 15: Goal completion by control profile**
    - **Validates: Requirements 34.1, 34.3, 34.4, 34.5, 34.6, 34.7, 34.8, 16.6, 14.5, 14.7, 14.8, 14.9, 14.11**

  - [ ] 11.6 Write profile validation unit tests in `tests/control/test_validation.py` (planned, not built in v0.1)
    - Each missing or out-of-range field is named; passive leaves ctrl at model values; a Differential_Drive Run past its limit before the goal reports Timed Out with the limit and distance to the final waypoint (14.10)
    - _Requirements: 12.1, 12.2, 12.5, 12.6_

  - [ ] 11.7 Implement an in-process stepper in `navtrace/sim/stepper.py` and tune example waypoints (partly built in v0.1, left unticked: examples are tuned and run headless, but `navtrace/sim/stepper.py` does not exist; `navtrace/sim/session.py` is used)
    - Reused later by the worker and replay; adjust `nominal.json` and `robust.json` hand-placed waypoints so the robot genuinely navigates around significant obstacles with collisions enabled and no obstacle sensing; `incident.json` drives into the blockage
    - _Requirements: 2.2, 3.3, 3.5, 3.6, 3.7, 3.8, 4.2_

  - [ ] 11.8 Write example outcome tests in `tests/examples/test_example_outcomes.py` (partly built in v0.1, left unticked: outcome tests live in `tests/examples/test_example_models.py`, not the named file)
    - Nominal and robust reach the final waypoint within the maximum duration; robust peak contact force stays below its Detector_B threshold while minor contact is allowed, collision detection stays enabled and no significant obstacle is pushed or passed through; incident robot stays blocked while commanded forward; two runs agree within tolerances
    - _Requirements: 2.2, 3.2, 3.3, 3.5, 3.8, 4.2, 5.2_

- [ ] 12. Checkpoint: control profiles
  - Run `pytest -q`; report changed files and limitations; do not proceed if core tests fail.
  - Ensure all tests pass, ask the user if questions arise.

- [ ] 13. Batch 6: worker protocol, simulation lifecycle and live monitor (partly built in v0.1 as a vertical slice; sub-tasks marked individually)
  - [ ] 13.1 Implement telemetry extraction in `navtrace/sim/telemetry.py` (planned, not built in v0.1)
    - Bounded signal set at the documented sample rate (50 Hz proposal)
    - _Requirements: 15.1, 15.6_

  - [ ] 13.2 Implement Run_Configuration defaults and validation in `navtrace/sim/run_config.py` (planned, not built in v0.1)
    - Defaults from the example config; validation drives Start enablement; initial position only for free-joint base bodies (OQ-23)
    - _Requirements: 9.2, 12.6, 13.1, 13.2_

  - [ ] 13.3 Implement the worker-to-main protocol in `navtrace/sim/protocol.py` (partly built in v0.1, left unticked: `navtrace/sim/protocol.py` has the envelope helper only, no protocol tests)
    - Message types TELEMETRY, STATE_CHECKPOINT, CONTROL_INPUT, RUN_STATUS, WORKER_EXIT; envelope with type, run id, Sequence_Number (starting at 0 per type per Run) and Step_Index; `multiprocessing.Queue` transport; bounded queues in messages (telemetry 500, checkpoint 64, control 4096, status 64, command 16, configurable, pending); telemetry queue drops the newest message and records a Gap; checkpoint and control queues never drop and stall the producer; one CONTROL_INPUT per step with K=1 in real-time mode and optional K=10 in as-fast mode; worker polls commands every 10 steps; `last_step_received` is the evidence boundary and no tail Gap is recorded; document layout, bounds and gap rules
    - _Requirements: 29.1, 29.2, 29.3, 29.4, 29.5, 29.6, 29.10, 29.12_

  - [ ]* 13.4 Write property test for queue policy in `tests/sim/test_prop_queue_policy.py` (planned, not built in v0.1)
    - **Property 9: Queue policy per message type**
    - **Validates: Requirements 29.3, 29.4, 29.5**

  - [ ]* 13.5 Write property test for the message envelope in `tests/sim/test_prop_envelope.py` (planned, not built in v0.1)
    - **Property 11: Message envelope and per-step control**
    - **Validates: Requirements 29.1, 29.2, 29.6, 13.11**

  - [ ] 13.6 Implement the main-process receiver in `navtrace/sim/receiver.py` (planned, not built in v0.1)
    - Discard messages from other run ids; detect Sequence_Number Gaps per type and Step_Index Gaps in CONTROL_INPUT; record worker exit status (exit code or signal) and whether WORKER_EXIT arrived; drain queues after an unexpected exit
    - _Requirements: 29.7, 29.8, 29.11, 30.2_

  - [ ]* 13.7 Write property test for gap detection in `tests/sim/test_prop_gap_detection.py` (planned, not built in v0.1)
    - **Property 10: Gap detection**
    - **Validates: Requirements 29.7, 29.8, 29.9**

  - [ ] 13.8 Implement the Simulation_Worker in `navtrace/sim/worker.py` (partly built in v0.1, left unticked: `navtrace/sim/worker.py` exists, no heartbeat)
    - Separate `spawn` process using the stepper; pause, resume and stop commands; real-time pacing or as-fast-as-possible; sends the protocol messages (checkpoint at step 0 and each interval with `mjSTATE_INTEGRATION`, a control input every step); never writes to disk
    - _Requirements: 13.3, 13.4, 13.6, 13.7, 28.3, 32.1_

  - [ ] 13.9 Implement the WorkerSupervisor and status machine in `navtrace/sim/supervisor.py` and `status.py` (partly built in v0.1, left unticked: `navtrace/sim/run_manager.py` runs the worker; no supervisor, status module or heartbeat timeout)
    - Start, pause, resume, stop, restart; Restart resets to the original initial conditions and the controller state and begins a new Run with a new run id, and never restores an Incident checkpoint; one Run at a time; liveness and heartbeat monitoring (2 s timeout, configurable, verify with the real worker); exactly one displayed status from the ten values; a Differential_Drive Run reporting its limit before goal completion ends Timed Out (Warning Timeout_Event, not Failed or Completed), never for actuator-test or passive Runs; Restart from Paused, Running, Capturing incident, Completed or Timed Out saves any in-progress capture as Partial with reason "Restart" before reset, closes the old Run as Terminated and starts a new run id; Timed Out status never changes the status of already captured Incidents (OQ-24 confirmed at Checkpoint 4)
    - _Requirements: 13.5, 13.6, 13.7, 13.8, 13.9, 13.10, 13.11, 13.12, 14.1, 14.2, 14.3, 14.5, 14.6, 14.7, 14.8, 14.9, 14.10, 14.11, 27.5, 27.6_

  - [ ] 13.10 Add Simulation Lab and Live Monitor API and UI (partly built in v0.1, left unticked: Simulation Lab and Live Monitor pages and run routes exist, covered by `tests/app/test_runs_api.py`)
    - Optional: vendor Plotly.js locally (state why, add after approval); otherwise simple canvas charts
    - `navtrace/app/routes_run.py` (REST controls, WebSocket at 5 Hz or faster); `lab.js` (Run_Configuration form, Start disabled with invalid fields named); `monitor.js` (status, time, step, key values, top-down trajectory on canvas, selectable charts, value-at-time inspection, Pause, Resume, Stop, Restart)
    - _Requirements: 13.1, 13.2, 15.1, 15.2, 15.3, 15.4, 15.5, 15.7, 28.2, 35.3_

  - [ ] 13.11 Write lifecycle tests in `tests/sim/test_lifecycle.py` (planned, not built in v0.1)
    - Real worker in as-fast mode: start, pause, resume, stop gives Terminated, restart gives a new run id and empty state, completion gives Completed, a Differential_Drive Run with too short a limit gives Timed Out (and an actuator-test or passive Run never does), worker kill gives Failed and the API still answers, a second concurrent Run is refused, invalid transitions are rejected; only the ten documented statuses ever appear
    - _Requirements: 13.5, 13.6, 13.7, 13.8, 13.9, 13.11, 14.1, 14.5, 14.6, 14.7, 14.8, 14.9, 27.5, 27.6_

- [ ] 14. Checkpoint: protocol, lifecycle and live monitor
  - Run `pytest -q`; report changed files and limitations; do not proceed if core tests fail.
  - Ensure all tests pass, ask the user if questions arise.

- [ ] 15. Batch 7: rolling recorder (partly built in v0.1 as a vertical slice; sub-tasks marked individually)
  - [ ] 15.1 Implement the Rolling_Buffer in `navtrace/recorder/rolling_buffer.py` (partly built in v0.1, left unticked: `navtrace/recorder/rolling_buffer.py` exists, no unit tests)
    - Main process only; holds telemetry, every control input and checkpoints; discards only entries with Step_Index earlier than the latest checkpoint at or before (now minus Pre_Event_Window); selects the Replay_Start_Checkpoint at or before (trigger minus window) or step 0; records nominal and actual pre-event duration; tracks memory against the documented bound (100 MB, configurable); at the bound, shortens the window to start at a later checkpoint, marks the incident Partial with the reason, and keeps replay Available from that checkpoint labelled "partial replay" (D4, Requirement 17.10)
    - _Requirements: 17.1, 17.2, 17.3, 17.9, 30.1, 32.2, 32.3, 32.4, 17.10, 32.5, 32.6, 32.7_

  - [ ]* 15.2 Write property test for retention in `tests/recorder/test_prop_rolling_buffer.py` (planned, not built in v0.1)
    - **Property 8: Rolling buffer retention and replay start selection**
    - **Validates: Requirements 17.1, 17.2, 17.9, 32.2, 32.3, 32.4, 32.5, 32.7**

  - [ ] 15.3 Wire the Rolling_Buffer into the supervisor and receiver (partly built in v0.1, left unticked: buffer is wired into `run_manager.py`, covered only by the end-to-end test)
    - Every accepted message is appended in the main process; the buffer survives worker exit
    - _Requirements: 17.1, 30.1_

  - [ ] 15.4 Write buffer wiring tests in `tests/recorder/test_buffer_wiring.py` (planned, not built in v0.1)
    - After a worker kill the buffer still holds received records; a Gap inside the retained window is recorded
    - _Requirements: 29.9, 30.1, 30.3_

- [ ] 16. Checkpoint: rolling recorder
  - Run `pytest -q`; report changed files and limitations; do not proceed if core tests fail.
  - Ensure all tests pass, ask the user if questions arise.

- [ ] 17. Batch 8: detectors, severity policy and incident grouping (partly built in v0.1 as a vertical slice; sub-tasks marked individually)
  - [ ] 17.1 Implement the detector base and engine in `navtrace/detectors/base.py` and `engine.py` (planned, not built in v0.1)
    - Settings: enabled, threshold, duration, severity, capture flag, explanation; Trigger_Record with identity, threshold, duration, severity, first-trigger time and step; severity policy (Info and Warning to the event log only unless capture enabled; Critical captures); report text as an observed condition with "cause not determined"
    - _Requirements: 16.1, 16.8, 16.9, 31.1, 31.2, 31.3, 31.4_

  - [x] 17.2 Implement Detector_A in `navtrace/detectors/stall.py` (done: `tests/detectors/test_stall.py`)
    - OQ-5 defaults, Critical in the incident example; "Possible robot stall" with example causes
    - _Requirements: 16.2, 16.9_

  - [ ] 17.3 Implement Detector_B in `navtrace/detectors/contact.py` (planned, not built in v0.1)
    - Selectable contact measurement and body or geom pair; "Excessive contact detected"
    - _Requirements: 16.3, 16.4_

  - [ ] 17.4 Implement Detector_C in `navtrace/detectors/instability.py` (planned, not built in v0.1)
    - OQ-4 sub-conditions and defaults; "Motion instability detected"
    - _Requirements: 16.5_

  - [ ] 17.5 Implement Timeout_Event and Runtime_Error_Event in `navtrace/detectors/events.py` (partly built in v0.1, left unticked: timeout ends the run as Timed Out and a runtime error ends it Failed, but `navtrace/detectors/events.py` does not exist)
    - Timeout only for Differential_Drive Runs that hit their limit before the goal, Severity Warning, Run ends Timed Out; never raised for actuator-test or passive Runs; Runtime_Error_Event Critical
    - _Requirements: 16.6, 16.7, 31.5, 31.6, 34.5, 34.7_

  - [ ] 17.6 Implement incident grouping and recovery in `navtrace/detectors/grouping.py` (planned, not built in v0.1)
    - Per-detector Armed, Triggered, InWindow and Recovering states; any capture-enabled trigger during an active capture window (contributor or not) joins the active Incident as a Trigger_Record ordered by Step_Index, window end measured from the first record; after the window ends, a Genuinely_Different_Detector (identity differs from every Contributor_Detector of the previous Incident, compared by identity only) opens a new Incident even while a contributor is still Recovering, with its own Replay_Start_Checkpoint and Retained_Window; a Contributor_Detector opens a new Incident only after its own Recovery (cleared for Recovery_Hold, default 2.0 s, configurable, no window active); a contributor re-triggering before Recovery writes an event log entry only
    - _Requirements: 31.7, 31.8, 31.9, 31.10, 31.11, 31.12, 31.13, 31.14, 31.15, 31.16, 31.17_

  - [ ]* 17.7 Write property test for detector triggers in `tests/detectors/test_prop_detector_triggers.py` (planned, not built in v0.1)
    - **Property 7: Detector triggers exactly when its condition holds**
    - **Validates: Requirements 16.2, 16.3, 16.5**

  - [ ]* 17.8 Write property test for severity, grouping and recovery in `tests/detectors/test_prop_grouping.py` (planned, not built in v0.1)
    - **Property 14: Severity policy, incident grouping and recovery**
    - Include cases: different detector during window joins; different detector after window while a contributor Recovering opens a new Incident; contributor after Recovery opens a new Incident; contributor before Recovery logs only
    - **Validates: Requirements 31.1, 31.2, 31.3, 31.4, 31.5, 31.6, 31.7, 31.8, 31.9, 31.11, 31.12, 31.13, 31.14, 31.15, 31.16, 31.17**

  - [ ] 17.9 Wire the detector engine into the supervisor and Live Monitor (partly built in v0.1, left unticked: Detector_A is wired into the run manager and Live Monitor only)
    - Evaluate each record in the main process; publish detector states; log Info and Warning triggers
    - _Requirements: 15.5, 16.1, 16.8, 31.1, 31.2_

  - [ ] 17.10 Write detector scenario tests in `tests/detectors/test_example_detection.py` (partly built in v0.1, left unticked: only Detector_A on the incident example is tested)
    - Nominal and robust runs trigger no detector (minor robust contact below threshold allowed); the incident run triggers Detector_A while in contact; Timeout_Event (Warning) and Timed Out status when a Differential_Drive maximum duration is too short; passive and actuator-test runs raise no Timeout_Event; two different detectors triggering after a window produce two Incidents
    - _Requirements: 2.3, 3.4, 3.5, 4.2, 16.6, 16.10, 16.11, 31.14, 34.5, 34.7_

- [ ] 18. Checkpoint: detectors
  - Run `pytest -q`; report changed files and limitations; do not proceed if core tests fail.
  - Ensure all tests pass, ask the user if questions arise.

- [ ] 19. Batch 9: incident capture and storage (partly built in v0.1 as a vertical slice; sub-tasks marked individually)
  - [ ] 19.1 Implement the Incident model and status evaluation in `navtrace/incidents/model.py` (planned, not built in v0.1)
    - Incident with ordered Trigger_Records, windows, Gaps, worker exit and checkpoints per the design schema; functions computing Capture_Status with missing items and Replay_Availability naming the missing or mismatched item
    - _Requirements: 18.1, 18.2, 18.3, 18.4, 18.5, 18.6, 18.7, 29.9, 32.6, 32.8_

  - [ ]* 19.2 Write property test for status evaluation in `tests/incidents/test_prop_status.py` (planned, not built in v0.1)
    - **Property 13: Capture status and replay availability**
    - **Validates: Requirements 18.3, 18.4, 18.5, 18.6, 18.7, 17.8**

  - [ ] 19.3 Implement the Incident_Store in `navtrace/incidents/store.py` (partly built in v0.1, left unticked: `navtrace/incidents/store.py` exists, tested through the end-to-end test only)
    - Write `incident.json`, `recording.npz` and the model and approved assets per incident; atomic write; load into Incident objects; malformed or truncated data reported as unreadable with file and reason while other incidents still list
    - _Requirements: 18.8, 26.1, 26.2, 26.3, 28.7_

  - [ ]* 19.4 Write property test for serialise round-trip in `tests/incidents/test_prop_store_roundtrip.py` (planned, not built in v0.1)
    - **Property 1: Incident serialise round-trip**
    - **Validates: Requirements 26.4, 26.2, 18.8**

  - [ ]* 19.5 Write property test for malformed data in `tests/incidents/test_prop_malformed.py` (planned, not built in v0.1)
    - **Property 21: Malformed stored data is reported, not fatal**
    - **Validates: Requirements 26.3**

  - [ ] 19.6 Implement the capture sequence in `navtrace/recorder/capture.py` and wire it into the supervisor (partly built in v0.1, left unticked: `navtrace/recorder/capture.py` exists, tested through the end-to-end test only)
    - On a capture trigger: freeze pre-event evidence from the Replay_Start_Checkpoint, show Capturing incident, record the Post_Event_Window, save; continue monitoring; join overlapping triggers per the grouping rules; early Run end (including a Timed Out limit while a window is open) saves Partial with the actual post-event duration; Restart during capture finalises the Incident as Partial with reason "Restart" and the actual post-event duration before reset; a Timed Out Run leaves already saved Incidents unchanged; Critical-stops-simulation after the post window; Runtime_Error_Event saves an Incident from the main-process buffer with Partial or Failed, last step, exit status and no post-event evidence
    - _Requirements: 13.10, 13.13, 14.4, 14.11, 17.4, 17.5, 17.6, 17.7, 17.8, 30.2, 30.3, 30.4, 30.5, 30.6, 30.7, 31.5, 31.14, 34.8_

  - [ ]* 19.7 Write property test for evidence after worker failure in `tests/incidents/test_prop_worker_failure.py` (planned, not built in v0.1)
    - **Property 12: Evidence survives worker failure**
    - **Validates: Requirements 30.2, 30.3, 30.4, 30.6, 30.7, 29.11**

  - [ ]* 19.8 Write property test for lifecycle and Restart in `tests/sim/test_prop_lifecycle_restart.py` (planned, not built in v0.1)
    - **Property 16: Lifecycle transitions and Restart**
    - Cover all ten statuses, Restart during an active capture (Partial, reason "Restart", new run id, empty buffer, no checkpoint restored) and Timed Out transitions
    - **Validates: Requirements 13.6, 13.7, 13.8, 13.9, 13.10, 13.11, 13.12, 14.1, 14.7, 14.8**

  - [ ] 19.9 Write capture integration tests in `tests/incidents/test_capture_integration.py` (partly built in v0.1, left unticked: covered by `tests/acceptance/test_slice_end_to_end.py`, not the named file)
    - Incident example yields a Complete, Available Incident on disk; stop during the post window gives Partial; killing the worker gives a Partial Incident with exit status; Restart during capture finalises Partial "Restart" and starts a new run id; a Timed Out Run keeps its Critical Incident Complete and Available; short run records actual pre-event duration; a Detector_A incident followed by a different detector after the window yields a second Incident; unwritable store gives Failed with a logged reason; the local service stays responsive without a worker
    - _Requirements: 4.3, 13.10, 13.11, 14.11, 17.8, 17.9, 18.3, 18.4, 18.5, 18.8, 30.8, 31.14, 34.8_

- [ ] 20. Checkpoint: incident capture and storage
  - Run `pytest -q`; report changed files and limitations; do not proceed if core tests fail.
  - Ensure all tests pass, ask the user if questions arise.

- [ ] 21. Batch 10: incident library and detail UI (partly built in v0.1 as a vertical slice; sub-tasks marked individually)
  - [ ] 21.1 Implement library queries in `navtrace/incidents/library.py` (planned, not built in v0.1)
    - Rows with date and time, project, detector, severity, description, Capture_Status, Replay_Availability; filters by project, date range, detector and severity; severity counts for the Welcome screen
    - _Requirements: 1.4, 19.1, 19.2, 19.3_

  - [ ]* 21.2 Write property test for filtering in `tests/incidents/test_prop_library_filter.py` (planned, not built in v0.1)
    - **Property 20: Incident-library filtering**
    - **Validates: Requirements 19.2, 19.3**

  - [ ] 21.3 Add incident API routes and UI (partly built in v0.1, left unticked: Incidents page and incident routes exist)
    - `navtrace/app/routes_incidents.py`; `incidents.js` and `incident_detail.js`: description, timeline (pre-event start, trigger, post-event end), charts, exact detector condition and threshold, trigger records, cursor value inspection, statuses, replay and export placeholders; observed-condition wording, no root-cause text
    - _Requirements: 4.4, 19.1, 20.1, 20.2, 20.3, 20.4, 20.5, 20.6, 20.7_

  - [ ] 21.4 Write incident API tests in `tests/app/test_incidents_api.py` (partly built in v0.1, left unticked: incident routes are tested in `tests/app/test_runs_api.py`, not the named file)
    - Required fields; nearest-sample lookup; "cause not determined" wording and no root-cause claims; Welcome counts match
    - _Requirements: 1.4, 16.9, 19.1, 20.4, 20.5, 20.7_

- [ ] 22. Checkpoint: incident library and detail
  - Run `pytest -q`; report changed files and limitations; do not proceed if core tests fail.
  - Ensure all tests pass, ask the user if questions arise.

- [ ] 23. Batch 11: state restoration and replay (partly built in v0.1 as a vertical slice; sub-tasks marked individually)
  - [ ] 23.1 Implement the Replay_Engine in `navtrace/replay/engine.py` (partly built in v0.1, left unticked: `navtrace/replay/engine.py` exists, tested through the end-to-end test only)
    - Fresh `spawn` Replay_Process; decline Unavailable incidents listing missing items; compile the stored model copy; restore the Replay_Start_Checkpoint with `mj_setState`; apply recorded controls one per step in order; pause, resume, "Replay from start" to the same checkpoint, scrub; label later-checkpoint replays as partial; never start from trigger-time state only; compile failure gives Replay unavailable; output comes only from stepped physics; one replay at a time
    - Do NOT reject a MuJoCo version, OS or CPU architecture mismatch up front (unlike the Batch 1A spike): attempt the replay when the stored model compiles and the `mj_stateSize` for `mjSTATE_INTEGRATION` equals the stored Checkpoint length, and report the environment values for the comparator; otherwise return Replay unavailable with the reason (compile error or state-size mismatch)
    - Apply control row k at state k (Step_Index convention)
    - _Requirements: 21.1, 21.2, 21.3, 21.4, 21.5, 21.6, 21.7, 21.8, 21.10, 21.11, 21.12, 21.13, 21.14, 27.5_

  - [ ]* 23.2 Write property test for fresh-process replay in `tests/replay/test_prop_replay.py` (planned, not built in v0.1)
    - **Property 18: Replay from a fresh process reproduces the record**
    - **Validates: Requirements 21.2, 21.3, 21.12, 21.13, 23.4**

  - [ ] 23.3 Write replay unit tests in `tests/replay/test_engine.py` (planned, not built in v0.1)
    - Unavailable incident declined; corrupted model gives Replay unavailable; pause, resume, replay from start and scrub; positions come from `mjData`; replay is separate from Simulation_Lab Restart
    - _Requirements: 21.4, 21.5, 21.6, 21.7, 21.8, 21.10, 21.11, 13.12_

  - [ ] 23.4 Add replay API routes and UI controls (partly built in v0.1, left unticked: replay route and UI button exist)
    - `navtrace/app/routes_replay.py`; replay controls and replayed against original measurements in `incident_detail.js`
    - _Requirements: 21.5, 21.6, 21.7, 21.8, 21.9, 21.13_

- [ ] 24. Checkpoint: replay
  - Run `pytest -q`; report changed files and limitations; do not proceed if core tests fail.
  - Ensure all tests pass, ask the user if questions arise.

- [ ] 25. Batch 12: replay comparison and portable export and import (partly built in v0.1 as a vertical slice; sub-tasks marked individually)
  - [ ] 25.1 Implement the Replay_Comparator in `navtrace/replay/comparator.py` (partly built in v0.1, left unticked: `navtrace/replay/comparator.py` exists with the four outcomes and approved tolerances, no comparator unit tests)
    - Per signal: maximum absolute difference, RMS difference, first step exceeding tolerance, computed whenever a replay ran
    - Four outcomes: Replay unavailable (missing or incompatible evidence), "Environment differs — comparison only" (MuJoCo version, OS or CPU architecture differs, whatever the differences), Matched, Different (naming signals); Matched and Different only in a Same_Environment; no tolerance larger than the approved ones
    - Tolerances: position 1e-6 m; joint angle 1e-6 rad; yaw 1e-6 rad using the wrapped difference into (-pi, pi]; linear and angular velocity 1e-5; simulation time 1e-9 s; displayed with every result
    - The 0.01 m / 0.01 rad idea is withdrawn; wording is tolerance-checked reproduction
    - _Requirements: 22.1, 22.2, 22.3, 22.4, 22.5, 22.6, 22.7, 22.8, 22.9, 22.10, 22.11, 22.12_

  - [ ] 25.2 Implement the Exporter in `navtrace/export/exporter.py` (planned, not built in v0.1)
    - `incident-<id>.navtrace.zip` with `package.json` (Package_Format_Version 1), `incident.json`, `recording.npz`, `model/`; only Importer-accepted files; exclude and record scripts, binaries, libraries and plugins; record Partial status and missing items; report path and size
    - _Requirements: 24.1, 24.2, 24.3, 24.4, 24.5_

  - [ ]* 25.3 Write property test for the comparator in `tests/replay/test_prop_comparator.py` (planned, not built in v0.1)
    - **Property 17: Comparison result reflects tolerances**
    - **Validates: Requirements 22.1, 22.2, 22.3, 22.4**

  - [ ] 25.4 Implement the Package_Importer in `navtrace/export/package_importer.py` (planned, not built in v0.1)
    - Safe zip extraction (reject absolute and traversal names); check format version stating found and supported; verify Model_Hash and each Asset_Hash naming mismatches; re-apply Batch 4 checks; add the incident to the store
    - _Requirements: 25.1, 25.2, 25.3, 25.4, 25.5_

  - [ ]* 25.5 Write property test for package round-trip in `tests/export/test_prop_package_roundtrip.py` (planned, not built in v0.1)
    - **Property 2: Export and import package round-trip**
    - **Validates: Requirements 25.6, 24.1**

  - [ ]* 25.6 Write property test for hash verification in `tests/export/test_prop_hash_verification.py` (planned, not built in v0.1)
    - **Property 19: Hash verification detects tampering**
    - **Validates: Requirements 25.1, 25.2, 25.3**

  - [ ] 25.7 Write package safety tests in `tests/export/test_package_safety.py` (required) (planned, not built in v0.1)
    - Planted script or `.so` excluded and recorded; zip-slip member, DTD model, plugin declaration and unsupported version rejected with reasons; nothing executes
    - _Requirements: 24.2, 24.3, 25.2, 25.4, 7.10_

  - [ ] 25.9 Write property test for environment difference in replay in `tests/replay/test_prop_environment_difference.py` (required) (planned, not built in v0.1)
    - **Property 23: Environment difference never fails replay by itself**
    - Use a faked recorded environment value and a tampered Checkpoint length; one real MuJoCo case, the rest synthetic
    - **Validates: Requirements 21.11, 21.14, 22.7, 22.8, 22.10, 23.5**

  - [ ] 25.8 Add comparison and export API routes and UI (partly built in v0.1, left unticked: comparison is shown after replay; export is not built)
    - `navtrace/app/routes_export.py`; metrics, tolerances and environment note in `incident_detail.js`; export action showing path and size; open-package action in `incidents.js`
    - _Requirements: 20.6, 22.2, 22.6, 22.7, 24.4, 25.5_

- [ ] 26. Checkpoint: comparison and export
  - Run `pytest -q`; report changed files and limitations. Package safety tests must pass.
  - Ensure all tests pass, ask the user if questions arise.

- [ ] 27. Batch 13: UX polish and end-to-end acceptance (partly built in v0.1 as a vertical slice; sub-tasks marked individually)
  - [ ] 27.1 Polish the Welcome screen, add Settings and wording checks (partly built in v0.1, left unticked: System Info page exists, tested in `tests/app/test_shell.py`; wording checks are partial)
    - Settings: data and export directories, windows, Recovery_Hold, Goal_Tolerance, Dwell_Period, thresholds; `tests/app/test_wording.py` scans user-facing text for "sandboxed", "isolated", "secure" (import context), root-cause claims and bit-identical claims
    - _Requirements: 1.1, 1.2, 1.3, 1.4, 10.7, 16.9, 20.7, 22.8, 31.10, 34.2_

  - [ ] 27.2 Write the critical acceptance test in `tests/acceptance/test_replay_after_process_exit.py` (required) (partly built in v0.1, left unticked: replay after the original process ended is tested in `tests/acceptance/test_slice_end_to_end.py`, not the named file)
    - Run the Incident_Example until the Detector_A incident is saved; terminate the worker; in a new process load the incident, restore the checkpoint at or before the window start, replay and assert Matched; repeat after relaunching the app on the same data directory; also replay with a changed recorded environment value and assert "Environment differs — comparison only", never Matched
    - _Requirements: 23.1, 23.2, 23.3, 23.4_

  - [ ] 27.3 Write Phase 4 demonstration acceptance tests in `tests/acceptance/test_phase4_demo.py` (required) (planned, not built in v0.1)
    - Nominal run without incident; robust run without false incident; failure run with automatic capture; open the incident after the original process ends; replay and compare; import one MJCF and one URDF model (per the URDF decision) and run them; export and open the package in a fresh data directory and replay
    - _Requirements: 1.2, 2.3, 3.4, 4.3, 4.4, 4.5, 6.2, 7.2, 7.3, 23.2, 24.1, 25.5_

  - [ ]* 27.4 Write responsiveness smoke tests in `tests/perf/test_responsiveness.py` (marked `slow`) (planned, not built in v0.1)
    - Controls respond within 500 ms; refresh at least 5 Hz; real-time within 10 percent; combined memory below 1.5 GB; incident list with 100 incidents loads within 2 s (OQ-8)
    - _Requirements: 13.3, 15.2, 27.2, 27.3, 27.4_

- [ ] 28. Final checkpoint
  - Run `pytest -q` and `pytest -q -m slow`; report changed files, outcomes and known limitations; confirm 27.2 and 27.3 pass.
  - Ensure all tests pass, ask the user if questions arise.

## Notes

- Batch 1A is accepted. Only Batch 1B is approved next; Batch 1B measurement runs (3.4, 3.5, 3.6) execute alone for valid timings.
- Tasks marked with `*` are optional. Required regardless (also 25.9): Batch 1A tests (including 1.10), replay-after-process-exit (27.2), Phase 4 acceptance (27.3), and import and package safety tests (9.5, 9.6, 9.7, 25.7).
- Run pytest in single-run mode only; never use watch mode. Tests use `tmp_path` and never touch the real data directory or user files.
- Property tests are pytest-based. Hypothesis is optional (task 5.5) and no required test depends on it.
- No dependency is installed before the user approves the first implementation batch; every install is preceded by a stated reason.
- The tenth status "Timed Out" is a deviation from the product brief, confirmed by the user at Checkpoint 4 (OQ-24, D10).
- Nothing outside the project directory is written by tests or tooling, except the user-approved virtual environment `.venv/` inside it.
- OQ-based defaults stay configurable and marked pending. If the user decides differently at checkpoint 2 or 4, update affected tasks first.
- Checkpoint 4 decisions D1 to D10 are recorded in requirements.md (7.11 to 7.14, 13.3, 17.10, 27.3, 29.3, 29.5, 29.13, 30.9, 30.10, 33.11 to 33.13, OQ-1, OQ-2, OQ-7, OQ-8, OQ-24), design.md and `.kiro/steering/decisions.md`. Batch 2 has not been approved or started.
- Each task references requirement numbers for traceability.

## Task Dependency Graph

```json
{
  "waves": [
    { "id": 0, "tasks": ["1.1"] },
    { "id": 1, "tasks": ["1.2"] },
    { "id": 2, "tasks": ["1.3", "1.4"] },
    { "id": 3, "tasks": ["1.5"] },
    { "id": 4, "tasks": ["1.6"] },
    { "id": 5, "tasks": ["1.7"] },
    { "id": 6, "tasks": ["1.8"] },
    { "id": 7, "tasks": ["1.9"] },
    { "id": 8, "tasks": ["1.10"] },
    { "id": 9, "tasks": ["1.11"] },
    { "id": 10, "tasks": ["2"] },
    { "id": 11, "tasks": ["3.1", "3.2", "3.3", "3.4", "3.5", "3.6"] },
    { "id": 12, "tasks": ["3.7"] },
    { "id": 13, "tasks": ["4"] },
    { "id": 14, "tasks": ["5.1", "5.2"] },
    { "id": 15, "tasks": ["5.3", "5.5"] },
    { "id": 16, "tasks": ["5.4"] },
    { "id": 17, "tasks": ["6"] },
    { "id": 18, "tasks": ["7.1", "7.2"] },
    { "id": 19, "tasks": ["7.3"] },
    { "id": 20, "tasks": ["7.4"] },
    { "id": 21, "tasks": ["8"] },
    { "id": 22, "tasks": ["9.1", "9.2", "9.3", "9.4"] },
    { "id": 23, "tasks": ["9.5", "9.6", "9.7", "9.8", "9.9"] },
    { "id": 24, "tasks": ["9.10"] },
    { "id": 25, "tasks": ["9.11"] },
    { "id": 26, "tasks": ["9.12"] },
    { "id": 27, "tasks": ["9.13"] },
    { "id": 28, "tasks": ["9.14", "9.15"] },
    { "id": 29, "tasks": ["9.16"] },
    { "id": 30, "tasks": ["10"] },
    { "id": 31, "tasks": ["11.1"] },
    { "id": 32, "tasks": ["11.2", "11.4"] },
    { "id": 33, "tasks": ["11.3", "11.5", "11.6", "11.7"] },
    { "id": 34, "tasks": ["11.8"] },
    { "id": 35, "tasks": ["12"] },
    { "id": 36, "tasks": ["13.1", "13.2", "13.3"] },
    { "id": 37, "tasks": ["13.4", "13.5", "13.6"] },
    { "id": 38, "tasks": ["13.7", "13.8"] },
    { "id": 39, "tasks": ["13.9"] },
    { "id": 40, "tasks": ["13.10"] },
    { "id": 41, "tasks": ["13.11"] },
    { "id": 42, "tasks": ["14"] },
    { "id": 43, "tasks": ["15.1"] },
    { "id": 44, "tasks": ["15.2", "15.3"] },
    { "id": 45, "tasks": ["15.4"] },
    { "id": 46, "tasks": ["16"] },
    { "id": 47, "tasks": ["17.1"] },
    { "id": 48, "tasks": ["17.2", "17.3", "17.4", "17.5"] },
    { "id": 49, "tasks": ["17.6"] },
    { "id": 50, "tasks": ["17.7", "17.8", "17.9"] },
    { "id": 51, "tasks": ["17.10"] },
    { "id": 52, "tasks": ["18"] },
    { "id": 53, "tasks": ["19.1"] },
    { "id": 54, "tasks": ["19.2", "19.3"] },
    { "id": 55, "tasks": ["19.4", "19.5", "19.6"] },
    { "id": 56, "tasks": ["19.7", "19.8", "19.9"] },
    { "id": 57, "tasks": ["20"] },
    { "id": 58, "tasks": ["21.1"] },
    { "id": 59, "tasks": ["21.2", "21.3"] },
    { "id": 60, "tasks": ["21.4"] },
    { "id": 61, "tasks": ["22"] },
    { "id": 62, "tasks": ["23.1"] },
    { "id": 63, "tasks": ["23.2", "23.3", "23.4"] },
    { "id": 64, "tasks": ["24"] },
    { "id": 65, "tasks": ["25.1", "25.2"] },
    { "id": 66, "tasks": ["25.3", "25.4"] },
    { "id": 67, "tasks": ["25.5", "25.6", "25.7", "25.8", "25.9"] },
    { "id": 68, "tasks": ["26"] },
    { "id": 69, "tasks": ["27.1"] },
    { "id": 70, "tasks": ["27.2", "27.3", "27.4"] },
    { "id": 71, "tasks": ["28"] }
  ]
}
```
