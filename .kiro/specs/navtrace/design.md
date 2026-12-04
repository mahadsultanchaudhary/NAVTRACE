# Design Document

## Release scope

**v0.1 implements a vertical slice of this document.** Built and tested: built-in and imported-model runs with the differential-drive profile, a worker process, a rolling buffer in the main process, Detector_A, incident capture to JSON and `.npz`, replay in a fresh process with the four comparison outcomes and the approved tolerances (tolerance-checked reproduction), import preflight with basic validation, browser upload, and the Projects, Simulation Lab, Live Monitor, Incidents and System Info pages.

Planned, not built in v0.1: Detectors B and C, incident grouping and recovery, portable export and package import, the full property-test suite (only Properties 3 and 4 have property tests), and a heartbeat for hung workers. Sections below marked "Status: planned, not built" or "Status: partly built" say which parts are unbuilt. Requirement numbers are unchanged. See `tasks.md` for the per-task state.

## Overview

NAVTRACE is a local-first MuJoCo monitoring, recording and replay tool. It runs a MuJoCo simulation in a separate worker process, keeps a bounded rolling history of telemetry, physics state and control inputs in the main process, preserves pre-event and post-event evidence when a configured detector triggers, and lets the developer reopen a saved incident after the original process has ended. Replay restores the saved physics state in a fresh process, applies the recorded controls in order, compares the result with the original record within documented tolerances, and can be exported as a portable incident package.

This design covers Requirements 1 to 36 in requirements.md. The user approved a set of decisions on 1 December 2026 that are recorded in Requirements 3, 13, 14, 16, 17, 18, 21, 26, 31 and 34, and in Requirements 28 to 36 generally. This revision incorporates them, including the confirmed decisions on Restart (OQ-14), incident grouping (OQ-15) and Waypoint_Follower obstacle handling (OQ-22). It also incorporates the Checkpoint 2 decisions of 1 December 2026: Batch 1A accepted, the final Replay_Tolerances (OQ-19, resolved), the four Comparison_Result outcomes, the Step_Index convention, and the test-directory rules of Requirement 35. It also incorporates the Checkpoint 4 decisions D1 to D10 after the Batch 1B review (OQ-1, OQ-2, OQ-24 resolved; the numeric placeholders of OQ-7 accepted as configurable and pending; the wording corrections of D8). Items that requirements.md still lists as OPEN (OQ-3, OQ-4, OQ-5, OQ-8 residual, OQ-9, OQ-12, OQ-13, OQ-20, OQ-23) are shown in this document as proposals and marked *(pending user approval)*. The section "Unresolved Technical Questions" at the end collects them in one list.

### Scope boundaries honoured by this design

The following are excluded and are not introduced anywhere in this design: ROS 2, Nav2, Gazebo, Podman, container hardening, pip-audit, Trivy, GitHub Actions, any database, any LLM dependency, any plugin system, MJZ import, and any execution of imported scripts, binaries, shared libraries or controller code. NAVTRACE drives models only with its three built-in control profiles. This design never describes imported models as "sandboxed", "isolated" or "secure", never claims a detector found a root cause, and never claims bit-identical replay across platforms. Replayed motion always comes from stepped MuJoCo physics, never from recorded screenshots, video or telemetry.

Nothing is installed or implemented by this document. The only dependencies NAVTRACE may use are the Approved_Dependencies: mujoco, numpy, fastapi, uvicorn, defusedxml, pytest, and httpx (tests only). Hypothesis and Plotly.js are optional.

### Research findings that shape the design

- **State capture and restore.** MuJoCo provides `mj_getState(m, d, state, sig)`, `mj_setState(m, d, state, sig)` and `mj_stateSize(m, sig)`, where `sig` is a bitmask of the `mjtState` enum. The signature `mjSTATE_INTEGRATION` combines the full physics state, user data and the warm-start accelerations, so it holds what is needed to resume integration. NAVTRACE captures and restores Checkpoints with this signature. ([MuJoCo state API](https://mujoco.readthedocs.io/en/stable/APIreference/APIfunctions.html#mj-getstate), [mjtState enum](https://mujoco.readthedocs.io/en/stable/APIreference/APItypes.html#mjtstate)). Content was rephrased for compliance with licensing restrictions.
- **Model editing for URDF.** MuJoCo parses MJCF and URDF into an editable `mjSpec`, which can be edited in memory and then compiled. MuJoCo does not import URDF transmissions, so a URDF compiles with zero actuators. NAVTRACE adds wheel actuators to the in-memory spec only (Requirement 33, conditional on Batch 1B). ([Model Editing](https://mujoco.readthedocs.io/en/stable/programming/modeledit.html)). Content was rephrased for compliance with licensing restrictions.
- **Spec serialisation.** An edited spec can be written back to an MJCF XML string. NAVTRACE stores that derived string as the model of the Project and of each Incident so a replay compiles the same actuated model.
- **Process-exit information.** Python's `multiprocessing.Process` reports `exitcode`, which is negative (the signal number) when the child was killed by a signal. Data already written to an OS pipe by a child stays readable by the parent after the child dies. The design relies on both facts for Requirements 29.11 and 30. Whether they hold at the required message rates is a Batch 1B measurement.

Genuine technical risks (replay divergence, mesh format support, URDF actuator injection, buffer memory, pacing overhead, crash evidence) are not settled on paper. They are scheduled as Batch 1A and Batch 1B in the "Feasibility" section.

### Plain-language architecture overview (for a developer new to AI coding tools)

NAVTRACE is one Python program that runs on your own laptop. Nothing talks to the internet. On start it opens a small web server that listens only on your own machine (address `127.0.0.1`), and you use it in a normal browser tab. A browser is the lightest way to draw charts and a map of where the robot went. There is no login and no cloud.

The physics runs in a second, separate program that NAVTRACE starts in the background, called the worker. Keeping physics in its own process means the window stays responsive, and NAVTRACE can notice when the physics process dies and tell you. The worker sends the main program a numbered stream of messages: telemetry (where the robot is, how fast), full physics snapshots called checkpoints (about once per simulated second), and the control command applied at every single step. Each message carries a run id, a sequence number and a step number. The main program checks those numbers, so a lost message shows up as a recorded gap and is never silently ignored.

The main program, not the worker, keeps the last stretch of that stream in memory, like a dashcam that records over itself. Because the memory lives in the main program, the evidence survives if the worker crashes. When a detector (a simple configurable rule such as "told to move but not moving") fires, NAVTRACE keeps the history back to the most recent checkpoint at or before the start of the pre-event window, records a while longer, and saves one incident to disk: JSON for the description and NumPy arrays for the numbers. Detectors that fire while an incident is still being recorded are grouped into that incident as separate trigger records. Once the recording window has ended, a detector of a different kind than any that contributed to the last incident can open a new incident straight away. A detector that already contributed must first stay quiet for a hold time (2 seconds of simulated time by default). If it fires again too early, NAVTRACE only writes a line in the event log. A navigation run that reaches its time or step limit before the robot arrives ends as "Timed Out", which is neither a success nor a failure, and any critical incident captured during that run is kept as it was saved.

To replay, NAVTRACE starts a brand new process, rebuilds the model from the copy saved inside the incident, restores the saved checkpoint, and steps physics while feeding in the recorded controls in order. It then compares the result with the original record and reports one of four outcomes, with the tolerances shown. On the same MuJoCo version, operating system and CPU architecture as the recording, the outcome is Matched or Different. If any of those three differs, NAVTRACE still steps the replay and shows the numerical differences, but reports "Environment differs — comparison only" and does not claim verification, however small the differences are. If the evidence is missing or unusable, the outcome is Replay unavailable. This is tolerance-checked reproduction. It does not promise identical bits on a different machine or MuJoCo version. Restart in the Simulation Lab is a different action: it resets to the original starting conditions and starts a new run.

You never give NAVTRACE a program to run for your robot. It drives models only with its three built-in control profiles. It reads and checks your model files, and refuses unsupported or dangerous content, but it never executes code from them. This is basic validation for trusted projects, not protection against hostile files.

### Technology choices and justification

| Concern | Choice | Why |
| --- | --- | --- |
| Language and core | Python 3, official `mujoco` bindings, NumPy | Mirrors the C API including `mj_getState`, `mj_setState` and `mjSpec`. NumPy arrays serialise to `.npz`. |
| Local service | FastAPI and uvicorn bound to `127.0.0.1` | Small HTTP and WebSocket surface. Loopback binding keeps it off the network without an auth system (Requirement 28.1). |
| Frontend | Plain HTML, CSS, vanilla JavaScript | No Node, bundler or framework. Served as static files (Requirement 28.2). |
| Charts | Plotly.js, optional, vendored locally | No CDN, so no network is needed at runtime (Requirement 35.3). If omitted, charts fall back to simple canvas drawing. |
| Visualisation | 2D top-down `<canvas>` | MVP visual. The recorder never depends on a 3D viewer (Requirement 28.5). |
| Process model | `multiprocessing` with the `spawn` start method, bounded queues | Crash detection, UI responsiveness, a fresh process for each replay. |
| Storage | JSON and `.npz` files in a managed directory | No database (Requirement 28.7). |
| XML safety | `defusedxml` pre-parse | Rejects DTD and external-entity documents before MuJoCo sees them (Requirement 8.5). |
| Tests | pytest, httpx (tests only) | Hypothesis is optional and not required (Requirement 35.4). |

## Architecture

### Process and module topology

```mermaid
graph TD
  subgraph Browser["Browser (127.0.0.1 only)"]
    UI["HTML/CSS/JS UI<br/>Projects, Lab, Live Monitor, Incidents, System Info"]
  end

  subgraph Main["Main_Process (FastAPI + uvicorn)"]
    API["HTTP + WebSocket API"]
    PM["Project Manager"]
    IMP["Importer + Model Inspector"]
    SUP["Worker Supervisor + Message Receiver"]
    REC["Flight Recorder (Rolling_Buffer, capture)"]
    DET["Detector engine + Incident grouping"]
    STORE["Incident Store (JSON + .npz)"]
    EXP["Exporter / Package Importer"]
    RLAUNCH["Replay launcher + Comparator"]
  end

  subgraph Worker["Simulation_Worker (separate process)"]
    STEP["MuJoCo stepping loop"]
    CTRL["Control profile"]
    TAP["State, telemetry and control tap"]
  end

  subgraph Replay["Replay_Process (fresh process per replay)"]
    RP["Compile stored model, mj_setState, step with recorded ctrl"]
  end

  UI <-->|REST + WebSocket| API
  API --> PM & IMP & REC & EXP & RLAUNCH
  SUP -->|spawn, commands| Worker
  Worker -->|enveloped messages over bounded queues| SUP
  SUP --> REC
  REC --> DET
  DET --> REC
  REC --> STORE
  RLAUNCH -->|spawn| Replay
  Replay -->|replayed measurements| RLAUNCH
  RLAUNCH --> STORE
  EXP --> STORE
```

Key rules:

- The worker owns the only live `mjModel` and `mjData` during a Run and never writes to disk.
- The Rolling_Buffer, the Flight_Recorder and the Detectors are in the Main_Process (Requirements 28.4 and 30.1). A worker crash cannot destroy evidence the Main_Process has already received.
- Only one Run and one replay exist at a time (Requirement 27.5).
- Every replay runs in a fresh Replay_Process started with the `spawn` method, which never inherits a stepped simulation. The Replay_Process receives only the path of the saved incident, not objects from the Main_Process.
- The Local_Service stays responsive with no worker running and keeps saved Incidents accessible (Requirement 30.8).

### Worker-to-main protocol

#### Envelope

Every Worker_Message has the same envelope, followed by a type-specific payload:

| Field | Meaning |
| --- | --- |
| `type` | One of the message types in the table below. |
| `run_id` | Identifier of the Run. The Main_Process discards any message whose `run_id` is not the active Run (this matters after Restart). |
| `seq` | Sequence_Number. Increases by exactly 1 for each message of the same `type` within a Run, starting at 0. |
| `step` | Step_Index the message describes, under the convention below. For RUN_STATUS and WORKER_EXIT it is the highest Step_Index of the state the worker reached. |

**Step_Index convention (approved after Batch 1A review).** State k is the state after k physics steps. Control row k is the control applied at state k and produces state k+1. A measurement row k describes state k. A CONTROL_INPUT message with `step` = k therefore carries the `ctrl` applied at state k, a TELEMETRY message with `step` = k carries measurements of state k, and a STATE_CHECKPOINT with `step` = k holds state k. The Checkpoint at step 0 is the initial state, and the first control message is step 0.
| `payload` | Type-specific content. |

#### Message types and queue policy

| Type (Requirement name) | Direction | Payload | Rate | Queue policy when the bound is reached | Initial bound *(pending user approval, measured in Batch 1B)* |
| --- | --- | --- | --- | --- | --- |
| TELEMETRY (Telemetry_Message) | Worker to main | simulation time, base pose, linear and angular velocity, joint positions and velocities, selected contact measurements | 50 Hz (OQ-7 proposal) | Droppable. When the queue is full the newest message (the one being offered) is discarded, because `multiprocessing.Queue` cannot remove its oldest entry (D6). The Main_Process records a Gap from the `seq` and `step` jump. | 500 messages |
| STATE_CHECKPOINT (Checkpoint_Message) | Worker to main | `mj_getState` vector with `mjSTATE_INTEGRATION`, simulation time | Step 0 and every Checkpoint_Interval (1.0 s sim time proposed) | Never dropped. The worker stalls stepping until space is free. | 64 messages |
| CONTROL_INPUT (Control_Input_Message) | Worker to main | the `ctrl` vector applied at state `step` (control row k, which produces state k+1) | Every simulation step | Never dropped. The worker stalls stepping until space is free. | 4096 messages |
| RUN_STATUS (Run_Status_Message) | Worker to main | profile progress (waypoint index, goal state), paused or running, limit reached | On change | Never dropped. Small, low rate. | 64 messages |
| WORKER_EXIT (Worker_Exit_Message) | Worker to main | exit reason, last Step_Index sent | Once | Never dropped. | 1 message |
| COMMAND | Main to worker | START, PAUSE, RESUME, STOP, RESTART, with an acknowledgement in RUN_STATUS | On user action | Not applicable. The worker polls commands every step and while stalled. | 16 messages |

The bounds are accepted at Checkpoint 4 (D3) as configurable placeholders, still marked pending. They count messages, not rows. With control batching of K rows per message, the worst-case backlog and the worst-case loss on a crash while the consumer is stalled are K times larger (Batch 1B: 79 s of simulated time at K=10 against 7.5 s at K=1 for the 4096 bound). Default batching is K=1 in real-time mode, with optional K=10 in as-fast mode. The worker polls the COMMAND queue every 10 steps (20 ms of simulation time at the example timestep) and while stalled. Transport is `multiprocessing.Queue` for every type (D6, D7). The values in this table are documented in Requirement 29.12.

#### Sequence diagram

```mermaid
sequenceDiagram
  participant W as Simulation_Worker
  participant Q as Bounded queues (per type)
  participant M as Main_Process receiver
  participant R as Flight_Recorder + Detectors
  W->>Q: STATE_CHECKPOINT seq 0, step 0
  loop each physics step n
    W->>Q: CONTROL_INPUT seq n, step n = ctrl applied at state n (blocks if full)
    W->>Q: TELEMETRY at 50 Hz (drops newest if full)
    opt every Checkpoint_Interval
      W->>Q: STATE_CHECKPOINT (blocks if full)
    end
  end
  Q->>M: deliver messages
  M->>M: check run_id, seq continuity, step continuity
  alt seq or step jump
    M->>R: record Gap(type, missing range)
  end
  M->>R: append to Rolling_Buffer, evaluate Detectors
  alt worker ends normally
    W->>Q: WORKER_EXIT(reason, last step)
    M->>R: close Run, record exit status
  else worker dies without WORKER_EXIT
    M->>M: drain queues to end of stream
    M->>M: read exit code or terminating signal
    M->>R: Runtime_Error_Event (Critical)
    R->>R: save Partial incident from received evidence
  end
```

#### Gap detection

The Main_Process keeps, per message type, the last `seq` and, for CONTROL_INPUT, the last `step`. A message is accepted in order and checked as follows:

1. If `run_id` differs from the active Run, the message is discarded and counted.
2. If `seq` is not the previous `seq` plus 1, a Gap is recorded with the message type and the missing `seq` range (Requirement 29.7).
3. For CONTROL_INPUT, if `step` is not the previous `step` plus 1, a Gap is recorded with the missing Step_Index range (Requirement 29.8).
4. For TELEMETRY, a `seq` jump is expected under load. The Gap is mapped to the Step_Index range between the neighbouring received messages (Requirement 29.5). A telemetry Gap does not affect replay.
5. If a Gap in CONTROL_INPUT or STATE_CHECKPOINT lies inside the Retained_Window of an Incident, that Incident gets Capture_Status Partial and Replay_Availability Unavailable, and the Gap is named in the incident (Requirement 29.9).

Because CONTROL_INPUT and STATE_CHECKPOINT are never dropped by the queues, a Gap in those types means a real fault, such as a bug. It is never a normal load effect. Rows lost at the end of a crashed worker leave no Gap, because no later message exists to reveal them (see `last_step_received` below).

#### Worker exit and failure handling

- Normal end: the worker sends WORKER_EXIT with the exit reason and last Step_Index, then exits. The Main_Process records the exit code and notes that WORKER_EXIT was received (Requirement 29.11).
- Unexpected end: the Main_Process drains all queues and pipes to end of stream, because bytes the worker already wrote remain readable. It then records the exit code, or the terminating signal when the code is negative, the last received Step_Index per message type, and that no WORKER_EXIT arrived. It raises a Runtime_Error_Event at Critical Severity (Requirement 30.2).
- The Flight_Recorder saves an Incident from the evidence already received, from the Replay_Start_Checkpoint to the last received Step_Index. Capture_Status is Partial, the last received Step_Index and the exit status are stored, and no post-event evidence is recorded (Requirements 30.3, 30.4, 30.7). If the metadata cannot be saved, Capture_Status is Failed and the developer is notified (Requirement 30.5).
- If that incident holds the Replay_Start_Checkpoint and a gap-free Control_History up to the last received Step_Index, Replay_Availability is Available for the range up to that step (Requirement 30.6).
- A worker that stops responding but has not exited is detected by a heartbeat (RUN_STATUS or any message within a timeout). The supervisor terminates it and treats the case as an unexpected exit. The timeout is 2 s, configurable (D9). Batch 1B measured 1.0 s on the tiny model only, so the value is verified again when the real worker is built *(pending verification)*. A paused but healthy worker keeps sending heartbeats, and a worker inside one long MuJoCo call looks hung. The receiver also guards against a large message cut off by a crash, which can block a reader on a pipe-based queue (end-of-stream or read timeout).
- Messages the worker had produced but not yet written when it died are lost, and nothing in the stream shows them. There is no "tail Gap": the Main_Process cannot know how far the worker got. `last_step_received` (the highest Step_Index received for CONTROL_INPUT) is the boundary of known evidence. Loss after it is unknown, is never recorded as a Gap, and is never claimed. Batch 1B measured tens of milliseconds of tail loss with `multiprocessing.Queue` and replay was still Matched up to the last received step in every measured case (D7). A synchronous Pipe or a shared-memory ring is not adopted.

## Components and Interfaces

Signatures below are illustrative contracts, not implementation.

### Project Manager (Requirement 6, 28)

```python
class ProjectManager:
    def create_from_example(self, example_id: str) -> Project: ...
    def create_from_import(self, preflight: PreflightReport) -> Project: ...   # only if ready_to_simulate
    def list(self) -> list[ProjectSummary]: ...        # name, model identity, Model_Hash, import status, features
    def reopen(self, project_id: str) -> Project: ...
    def remove(self, project_id: str, incidents: Literal["keep", "delete"]) -> None: ...
```

Removal never touches Original_Files (Requirement 6.5). If the Project has Incidents the caller must pass the `incidents` choice, collected by a UI prompt (Requirement 6.6). The default shown is "keep" *(OQ-20, pending user approval)*. Keeping Incidents keeps the managed model copies they need (Requirement 28.12).

On import the main model and every accepted asset are copied into NAVTRACE-managed storage, and all Runs, replays and reports use that copy. Original_Files keep their content, permissions and modification time (Requirements 28.9 to 28.11).

### Importer and preflight pipeline (Requirements 7 to 10)

Each stage can reject. Every rejection is recorded in the Preflight_Report. No imported bytes are executed at any stage (Requirement 7.10).

```mermaid
flowchart TD
  A["1. File-type allowlist<br/>main .xml/.urdf; assets STL/OBJ only"] --> B
  B["2. Path confinement<br/>reject absolute, parent traversal, escaping symlinks"] --> C
  C["3. XML safety pre-parse (defusedxml)<br/>reject DTD / external entities BEFORE compile"] --> D
  D["4. Forbidden-content scan<br/>plugins, MJZ, scripts, binaries, .so/.dll/.dylib"] --> E
  E["5. Import limits<br/>size, count, include depth, mesh count, complexity"] --> F
  F["6. MuJoCo compile<br/>(URDF: actuators absent until Requirement 33 flow)"] --> G
  G["7. Model inspection<br/>bodies, joints, actuators, sensors, candidate wheels"] --> H
  H["8. Preflight report"]
  A -.reject.-> H
  B -.reject.-> H
  C -.reject.-> H
  D -.reject.-> H
  E -.reject.-> H
  F -.compile error.-> H
```

Cheap, security-relevant checks run first. The XML pre-parse finishes before MuJoCo sees the file, because MuJoCo's compile would otherwise be the first parser to process a hostile DTD. Path confinement resolves each reference with `os.path.realpath` and requires the result to lie inside the Project_Directory (Requirements 8.1 to 8.4).

```python
class Importer:
    def run_preflight(self, main_file: Path, project_dir: Path, limits: ImportLimits) -> PreflightReport: ...

@dataclass
class PreflightReport:
    format: Literal["MJCF", "URDF"]
    parse_result: str; compile_result: str; model_name: str
    counts: dict                       # bodies, joints, actuators, sensors, geoms
    accepted_meshes: int
    missing_assets: list[str]; unsupported_assets: list[tuple[str, str]]
    invalid_paths: list[str]; forbidden_declarations: list[str]
    unsupported_features: list[str]
    limit_status: dict                 # per limit: {limit, measured, ok}
    ready_to_simulate: bool
    trust_warning: str                 # Requirement 10.6; never "sandboxed", "isolated" or "secure"
```

Mesh rules (OQ-2, decision D2): binary STL and OBJ only. ASCII STL is rejected with a NAVTRACE message, not only MuJoCo's. All other mesh extensions are rejected. Because MuJoCo performs none of these checks, the Importer preflights before compiling: path confinement (absolute paths, `../`, `meshdir` escapes, symlinks escaping the project, `<include>` outside the project), extension against content (binary STL size equals 84 + 50 x face count; OBJ is text), and file size and mesh count against the Import_Limits. `package://` is always rejected in the MVP (option P1), as are `file://` and `http://`. Numeric Import_Limits are proposals *(OQ-13, pending user approval)*.

### Model Inspector and URDF actuator workflow (Requirements 11 and 33)

```python
class ModelInspector:
    def inspect(self, model) -> ModelSummary: ...
    def candidate_wheel_joints(self, model) -> list[JointRef]: ...   # hinge joints; suggestions only
```

Batch 1B demonstrated in-memory actuator addition for one fixture and its variants (two driven wheels about the base y axis). The user chose option U1 at Checkpoint 4 (D1): build Requirement 33 as designed (Requirements 33.1, 33.2, 33.11). The steps are:

1. The Importer compiles the URDF. It has zero actuators, so the Differential_Drive_Profile is withheld and only the Passive_Profile is offered (Requirement 33.9).
2. The Model_Inspector proposes candidate wheel joints. These are suggestions only. The developer must confirm the left and right wheel joint (Requirements 11.4, 33.4, 33.10).
3. The developer supplies wheel radius (m), wheel separation (m) and actuator control limits. All three are required before anything is added (Requirement 33.5).
4. NAVTRACE adds two velocity actuators to an **in-memory `mjSpec`** with `MjSpec` editing. The original URDF and the managed copy are not modified (Requirement 33.3).
5. NAVTRACE recompiles and validates the modified model. On failure it shows a human-readable error and keeps Start disabled (Requirements 33.6, 33.7).
6. The edited spec is written to a derived MJCF string, stored with the Project and copied into every Incident. The added actuators, confirmed joints and limits are recorded in the Project and in each Incident (Requirement 33.8).

**Compatibility gate for the Differential_Drive_Profile.** The profile is offered for a model only when all of the following hold: a compiled model with a left and a right wheel actuator exists (native, or added through the flow above and revalidated); both wheel joints are developer-confirmed; radius and separation are positive; the base body for Measured_Movement is selected. Otherwise the profile is withheld and the Inspector says why.

**Integrator and gain (D5, option A).** URDF-derived models keep the Euler integrator. The default `kv` is 0.2, and NAVTRACE rejects any value where `kv * dt / wheel_inertia` is 1 or more, because `kv=2` blew up under Euler in Batch 1B. Switching to `implicitfast` was verified once by hand only and is not adopted. The derived model needs its mesh files stored with it, and the incident metadata gains the URDF fields (added actuators, confirmed joints, limits, derived MJCF).

**Unsupported layouts.** When the compatibility gate fails, only the Passive_Profile is offered, with the reasons shown, and the UI states the supported subset ("two driven wheels about the base y axis"). It never claims arbitrary URDF support.

**Fallback options considered and not adopted (Requirement 33.11).** For the record, the narrower workflows were:

- Option F1: URDF is accepted for the Passive_Profile only. Differential-drive control requires MJCF with actuators.
- Option F2: URDF is rejected with a message asking for an MJCF model, possibly produced by the developer outside NAVTRACE.
- Option F3: URDF is accepted and the developer is shown the exact MJCF actuator snippet to add themselves, then re-imports the MJCF.

None of these is part of the MVP. Option F3 can be added later without redesign.

### Control profiles and goal completion (Requirements 12 and 34)

```python
class ControlProfile(Protocol):
    def validate(self, cfg) -> list[str]: ...                  # names of invalid fields
    def compute_ctrl(self, model, data) -> np.ndarray: ...
    def goal_state(self, data, sim_time) -> GoalState: ...     # in_progress | complete
```

| Profile | Command rule | Completion rule (Requirement 34) | Timeout_Event |
| --- | --- | --- | --- |
| Differential_Drive_Profile | Waypoint_Follower clamps commanded linear and angular speed to the configured maximums (Requirement 12.3). | Base stays within Goal_Tolerance (default 0.15 m) of the final waypoint for the Dwell_Period (default 1.0 s sim time). | Raised (Warning) if the maximum duration or step count is reached first. The Run ends as Timed Out (Requirements 14.7, 34.7). |
| Actuator_Test_Profile | Each command is clamped to the configured bound and the model ctrlrange (Requirement 12.4). | Configured duration or step count reached. | Never raised. |
| Passive_Profile | No control beyond model-defined values. | Configured duration or step count reached. | Never raised. A Passive_Profile Run is never a navigation failure. |

Goal evaluation uses simulation data and runs inside the profile in the worker, deterministically, and is reported in RUN_STATUS. The Main_Process raises the Timeout_Event (Severity Warning) when a Differential_Drive Run reports its limit before goal completion, and the Run ends with Simulation_Status Timed Out. The Run Timed Out display shows the configured limit that was reached and the distance of the base from the final waypoint (Requirement 14.10). An Actuator_Test or Passive Run never reaches Timed Out. The Waypoint_Follower does no obstacle sensing, uses no obstacle map and does no path planning. Avoidance in the Robust_Example comes only from hand-placed waypoints stored in the profile configuration (OQ-22, resolved; Requirements 3.6 and 3.7). If any configuration value is missing or out of range, `validate` names the fields and Start stays disabled (Requirement 12.6). No mechanism exists to load an external controller (Requirement 12.7).

Measured_Movement for Detector_A is the planar speed of a selected base body, default the first free-joint body *(OQ-3, pending user approval)*.

### Built-in examples (Requirements 2 to 5)

| Example | Environment | Expected outcome | Contact policy |
| --- | --- | --- | --- |
| Nominal_Example | Clear indoor space, ordinary obstacles | Completed, zero Incidents, no Detector triggered | Nominal contact only |
| Robust_Example | Narrow passages, obstacles, tight turns | Completed, zero Incidents, no Critical trigger, no Detector triggered | MuJoCo collision detection stays enabled for every robot-to-obstacle pair. Minor contact is allowed while the peak contact force stays below the example's Detector_B threshold (Requirements 3.5 and 3.8). Significant obstacles are avoided by hand-placed waypoints. The Waypoint_Follower has no obstacle sensing or planning (Requirement 3.7). |
| Incident_Example | Blocked corridor, robot commanded forward | Detector_A triggers (Critical) while in contact; Complete, Available Incident | Contact with the blockage is the intended condition |

Examples use no random inputs, or inputs from a seed stored in the example configuration (Requirement 5.1).

### Simulation Worker and Supervisor (Requirements 13, 14, 27)

```python
def worker_main(model_xml: str, profile_cfg, run_cfg, run_id, queues, cmd_rx): ...
    # step 0: send STATE_CHECKPOINT. Each step: poll cmd_rx, compute ctrl,
    # send CONTROL_INPUT, mj_step, send TELEMETRY (50 Hz), STATE_CHECKPOINT (interval).

class WorkerSupervisor:
    def start(self, run: RunConfiguration) -> None: ...
    def pause(self); def resume(self); def stop(self); def restart(self): ...
    def is_alive(self) -> bool: ...
```

Real-time pacing keeps simulated time within 10 percent of wall-clock averaged over 5 s only when the machine can sustain real-time stepping for the loaded model. The UI always shows the achieved real-time factor and makes no real-time promise otherwise (Batch 1B: the tiny model paced within 0.05 percent, while the 500-body model reached at most 0.93 even without recording). Recording overhead is large for tiny models (one message per step cost the tiny model 83 percent of its as-fast speed), so as-fast runs may use optional control batching of K=10. As-fast-as-possible runs without pacing (Requirements 13.3, 13.4). When a never-dropped queue is full, the worker stalls stepping. Stall time is wall-clock delay only and does not change simulated results.

When the profile reports that the configured maximum duration or step count was reached, the worker sends a RUN_STATUS with the limit-reached flag and whether the goal was complete, then ends the Run normally with WORKER_EXIT. The Main_Process decides the final Simulation_Status from that report: Completed if the goal condition was met (or the Actuator_Test or Passive limit was reached), and Timed Out only for a Differential_Drive Run whose limit came first. The worker never reports a Timeout_Event for the other two profiles.

### Lifecycle and Restart (Requirements 13, 14)

Restart resets the simulation to the original initial conditions of the Run_Configuration (initial position and fixed seed) and resets the active controller (waypoint progress and internal state). It is separate from replay and never restores an Incident Checkpoint (Requirements 13.9 and 13.12). If a capture is in progress, the Flight_Recorder first finalises the Incident with the evidence already received, sets Capture_Status Partial, records the actual post-event duration and the reason "Restart", and only then lets the simulation reset (Requirement 13.10). The old Run record closes as Terminated and a new Run starts with a new run id and an empty Rolling_Buffer (Requirement 13.11).

```mermaid
stateDiagram-v2
  [*] --> Validating: import start
  Validating --> Compiling: file, path, XML checks pass
  Validating --> Failed: validation rejected
  Compiling --> Ready: compiled and validated
  Compiling --> Failed: compile error
  Ready --> Running: Start
  Running --> Paused: Pause
  Paused --> Running: Resume
  Running --> Capturing: capture-enabled trigger
  Capturing --> Running: incident saved, Run continues
  Capturing --> Completed: Critical stops simulation, after post-event window
  Running --> Completed: profile completion condition (Req 34)
  Running --> TimedOut: Differential_Drive limit reached before goal (Req 14.7, 34.7)
  Capturing --> TimedOut: Differential_Drive limit reached before goal; capture finalised Partial if window open
  Running --> Terminated: Stop
  Paused --> Terminated: Stop
  Capturing --> Terminated: Stop (capture finalised Partial)
  Running --> Failed: Runtime_Error_Event
  Capturing --> Failed: Runtime_Error_Event
  Running --> Restarting: Restart
  Paused --> Restarting: Restart
  Capturing --> Restarting: Restart
  Completed --> Restarting: Restart
  TimedOut --> Restarting: Restart
  Restarting --> Running: capture finalised Partial "Restart"; old Run Terminated; new run id; initial conditions; controller reset
  Completed --> [*]
  TimedOut --> [*]
  Failed --> [*]
  Terminated --> [*]
```

The displayed statuses are the ten values of Requirement 14.1: Ready, Validating, Compiling, Running, Paused, Capturing incident, Completed, Timed Out, Failed and Terminated. Exactly one is displayed at any time. "Capturing" is displayed as "Capturing incident". "Restarting" is a transient internal step and not a displayed status.

**Timed Out (tenth status).** Timed Out is a terminal status reached only by a Differential_Drive Run that hits its configured maximum duration or step count before the goal completion condition of Requirement 34.1. It is not Failed and not Completed (Requirement 14.8). Actuator_Test and Passive Runs never reach it (Requirement 14.9). A Timed Out Run raises a Timeout_Event at Warning, which follows the Warning rule of Requirement 31. A Critical incident captured during the Run is captured independently, is not suppressed or downgraded, and keeps the Capture_Status and Replay_Availability of its own capture (Requirements 14.11 and 34.8). If the limit arrives while a capture window is open, that capture is finalised under Requirement 17.8 as Partial with the actual post-event duration. **Deviation from the product brief:** the brief lists nine statuses, and "Timed Out" is a tenth, confirmed by the user at Checkpoint 4 (OQ-24, D10).

**Restart (OQ-14, resolved).** Restart saves any in-progress capture as Partial with the reason "Restart", closes the old Run record as Terminated and starts a new Run with a new run id (Requirements 13.10 and 13.11). No part of this is open.

### Flight Recorder, retention and replay start (Requirements 17, 18, 32)

The Rolling_Buffer holds Telemetry, STATE_CHECKPOINT vectors and every CONTROL_INPUT, in the Main_Process.

**Retention rule (Requirement 32.7).** Let `t_now` be the current simulation time and `P` the nominal Pre_Event_Window. Let `C*` be the latest Checkpoint with `time <= t_now - P`. The buffer discards entries with Step_Index earlier than `C*.step`. If no such Checkpoint exists (the Run is younger than `P`), nothing before step 0 exists to discard.

**Replay_Start_Checkpoint selection (Requirements 32.3 to 32.5).** At trigger time `t_trig`, the Replay_Start_Checkpoint is the latest Checkpoint with `time <= t_trig - P`, or the Step_Index 0 Checkpoint if none exists. The retained pre-event window then runs from that Checkpoint to the trigger and can exceed `P` by less than one Checkpoint_Interval. The Incident stores both the nominal `P` and the actual retained pre-event duration (Requirement 32.6).

**Capture.** On a capture-enabled trigger the recorder freezes the buffer from the Replay_Start_Checkpoint to the trigger step, keeps recording Telemetry, Checkpoints and CONTROL_INPUT until the Post_Event_Window (default 10 s) ends, then writes the Incident (Requirements 17.4 to 17.6). The Run then continues monitoring (Requirement 17.7). If the Run ends before the window closes, the recorder saves what it has, records the actual post-event duration and sets Partial (Requirement 17.8). The incident records the Model_Hash, every Asset_Hash, MuJoCo version, simulation configuration (timestep, integrator, options) and the Run_Configuration (Requirement 32.8).

**Capture_Status and Replay_Availability (Requirement 18).**

- Complete: every intended evidence item saved.
- Partial: metadata saved and one or more items missing, which are listed.
- Failed: metadata could not be saved.
- Replay_Availability is Available only when the model, approved assets, the Replay_Start_Checkpoint and a gap-free Control_History (one entry per step) from that Checkpoint to the end of recorded evidence are present and every stored hash verifies. Otherwise it is Unavailable and the missing or mismatched item is named.

### Detectors, severity policy and incident grouping (Requirements 16 and 31)

**Status: partly built.** Detector_A only. Detectors B and C, severity policy for grouping and incident grouping and recovery are planned, not built in v0.1.

```python
class Detector(Protocol):
    id: str; enabled: bool; threshold: float; duration: float
    severity: Severity; capture: bool; explanation: str
    def evaluate(self, window: TelemetryWindow) -> bool: ...   # is the trigger condition currently true
```

Detector_A reports "Possible robot stall", Detector_B "Excessive contact detected", Detector_C "Motion instability detected". Each report states an observed condition and that the cause is not determined. Detector_A lists example possible causes (blocked route, insufficient torque, controller behaviour, model configuration) (Requirement 16.9). Default thresholds for A, B and C are proposals *(OQ-4, OQ-5, pending user approval)*.

**Severity policy (Requirement 31).**

| Event | Severity | Run event log | Incident |
| --- | --- | --- | --- |
| Detector at Info | Info | Entry | No, unless capture enabled for that Detector |
| Detector at Warning | Warning | Entry | No by default. Yes if capture enabled |
| Detector at Critical | Critical | Entry | Yes by default |
| Timeout_Event | Warning | Entry | Follows the Warning rule |
| Runtime_Error_Event | Critical | Entry | Yes, Partial or Failed (Requirement 30) |

**Per-detector recovery state machine.** Each Detector identity (Detector_A, Detector_B, Detector_C, Timeout_Event, Runtime_Error_Event) has its own state.

```mermaid
stateDiagram-v2
  [*] --> Armed
  Armed --> Triggered: condition true for configured duration
  Triggered --> InWindow: capture-enabled and a window is active (Trigger_Record added to active incident)
  Triggered --> InWindow: capture-enabled, no window active, opens a new incident (see decision flow)
  Triggered --> Recovering: condition clears (log entry only if not capture-enabled)
  InWindow --> Triggered: window ended, condition still true
  InWindow --> Recovering: window ended, condition clear
  Recovering --> Triggered: condition true again before Recovery_Hold ends (contributor: log entry only, no new incident)
  Recovering --> Armed: cleared for Recovery_Hold and no window active
```

**Decision at trigger time.** The flow below is evaluated each time a capture-enabled Detector triggers. "Previous Incident" is the most recently opened Incident of the Run. A Detector is a Contributor_Detector if it added at least one Trigger_Record to that Incident. A Detector is a Genuinely_Different_Detector if its identity differs from the identity of every Contributor_Detector of that Incident. The test compares identities only (Requirement 31.16).

```mermaid
flowchart TD
  T["Capture-enabled Detector triggers"] --> W{"Capture window of an<br/>Incident active?"}
  W -- yes --> J["Add Trigger_Record to the active Incident<br/>(31.7, 31.15). Window end stays measured<br/>from the first Trigger_Record (31.8)"]
  W -- no --> P{"A previous Incident<br/>exists in this Run?"}
  P -- no --> N["Open a new Incident"]
  P -- yes --> G{"Genuinely_Different_Detector<br/>for the previous Incident?"}
  G -- yes --> N2["Open a new Incident, even if a contributor<br/>is still Recovering (31.14).<br/>Checkpoint and window selected independently (31.17)"]
  G -- no --> R{"Has this Detector<br/>recovered? (cleared for Recovery_Hold,<br/>no window active)"}
  R -- yes --> N3["Open a new Incident (31.11)"]
  R -- no --> L["No Incident. Event log entry only (31.12)"]
```

Grouping rules, kept at incident level:

1. While an Incident's capture window is active, any capture-enabled Detector that triggers, contributor or not, adds a Trigger_Record to that Incident. No second Incident is created (Requirements 31.7 and 31.15).
2. The Post_Event_Window end stays measured from the first Trigger_Record (Requirement 31.8).
3. After the window ended, a capture-enabled Genuinely_Different_Detector that triggers creates a new Incident, including while a Contributor_Detector of the previous Incident has not yet recovered (Requirement 31.14). This replaces the earlier rule that waited for every contributor.
4. After the window ended, a capture-enabled Contributor_Detector that triggers after its own Recovery creates a new Incident (Requirement 31.11).
5. After the window ended, a Contributor_Detector that triggers again before its own Recovery creates no Incident and writes an event log entry only (Requirement 31.12).
6. A new Incident selects its Replay_Start_Checkpoint and Retained_Window under Requirement 32 from its own first trigger, independently of the previous Incident (Requirement 31.17).
7. Trigger_Records inside an Incident are ordered by Step_Index (Requirement 31.13).
8. Recovery is cleared for the Recovery_Hold with no capture window active (Requirement 31.9). Recovery_Hold defaults to 2.0 s of simulation time and is configurable (Requirement 31.10).

### Replay Engine and Comparator (Requirements 21, 22, 23)

```python
class ReplayLauncher:
    def start(self, incident_id: str) -> ReplaySession: ...   # spawns a Replay_Process; declines if Unavailable

# inside the fresh Replay_Process:
def replay_main(incident_dir: Path, start_step: int | None, out_pipe): ...
    # 1. load incident.json and recording.npz from disk
    # 2. verify hashes; compile the stored model copy (derived MJCF for URDF origin).
    #    A compile failure or a state-size mismatch is reported as incompatible evidence.
    #    A MuJoCo version, OS or CPU architecture difference is NOT a reason to stop here:
    #    it is reported in the result so the comparator can label the replay.
    # 3. mj_resetData, then mj_setState(Replay_Start_Checkpoint, mjSTATE_INTEGRATION)
    # 4. for k from the checkpoint step: set data.ctrl = ctrl row k; mj_step; emit measurements of state k+1

class ReplayComparator:
    def compare(self, replay, recorded, tolerances, environment_check) -> ComparisonResult: ...
```

Replay rules:

- A fresh process compiles the model from the model and assets stored in the incident (Requirement 21.1). It has not stepped the simulation before.
- Replay always starts at the Replay_Start_Checkpoint. It never starts from the trigger-time state when presented as reproduction of the events before the trigger (Requirement 21.12). "Replay from start" returns to that Checkpoint (Requirement 21.8) and is separate from Simulation_Lab Restart.
- A replay starting at a later Checkpoint is labelled as a partial replay (Requirement 21.13).
- Controls are applied one entry per step in original order, with control row k applied at state k. Output comes from stepped MuJoCo physics only (Requirements 21.3 and 21.4).
- If an Incident has Replay_Availability Unavailable, replay is declined and the missing items are named (Requirement 21.10).

**Environment check, and a change from the Batch 1A spike.** The Replay_Process compares its MuJoCo version, operating system and CPU architecture with the `environment` values stored in the Incident. All three equal is a Same_Environment. The Batch 1A spike's replay child rejected a MuJoCo version mismatch before stepping, so a different version produced Replay unavailable. Under the Checkpoint 2 decision that behaviour is replaced. The production Replay_Process does not refuse to run because of an environment difference. It proceeds when both of these hold:

1. The stored model compiles in the replaying MuJoCo version.
2. The state size reported by `mj_stateSize` for `mjSTATE_INTEGRATION` on the compiled model equals the length of the stored Checkpoint vector.

Then the replay steps the recorded controls and the Comparison_Result is "Environment differs — comparison only" (Requirements 21.14 and 22.7). If condition 1 or condition 2 fails, the state cannot be restored in a meaningful way, and the Comparison_Result is Replay unavailable with the reason (compile error or state-size mismatch) (Requirement 21.11 and 22.10). Condition 2 is a size check only. It does not show that the state layout is semantically identical across versions, which is one reason the result never claims verification.

**Comparison_Result decision (Requirement 22).**

```mermaid
flowchart TD
  S["Replay finished or declined"] --> U{"Evidence usable?<br/>model, assets, Checkpoint present,<br/>hashes verify, no control Gap,<br/>model compiles, state size equal,<br/>replay ran, steps overlap"}
  U -- no --> RU["Replay unavailable (with reason)"]
  U -- yes --> E{"Same_Environment?<br/>MuJoCo version, OS and CPU architecture<br/>all equal the Incident record"}
  E -- no --> ED["Environment differs — comparison only<br/>Show per-signal differences.<br/>Never Matched or Different. No verification claim."]
  E -- yes --> T{"Every signal within<br/>its Replay_Tolerance?"}
  T -- yes --> M["Matched"]
  T -- no --> D["Different (name each exceeding signal)"]
```

Comparator rules:

- For each signal, the comparator reports the maximum absolute difference, the root-mean-square difference and the first Step_Index exceeding the Replay_Tolerance (Requirement 22.2). It computes and shows these in all four outcomes where a replay ran, including "Environment differs — comparison only".
- **Replay_Tolerances (OQ-19, resolved):** position 1e-6 m; joint angle 1e-6 rad; yaw 1e-6 rad; linear velocity 1e-5 m/s; angular velocity 1e-5 rad/s; simulation time 1e-9 s (Requirement 22.3). They are displayed with every Comparison_Result (Requirement 22.11).
- **Wrapped yaw.** The yaw difference is `wrap(a - b)` into (-pi, pi], so two yaw values that differ by a multiple of 2 pi have difference zero (Requirement 22.4).
- Matched and Different are produced only for a Same_Environment replay. "Environment differs — comparison only" is produced whenever the MuJoCo version, operating system or CPU architecture differs, regardless of how small the differences are, and the Incident_Detail_View lists the differing environment values and states that replay verification is not claimed (Requirements 22.7 to 22.9). No tolerance larger than those above is used to claim successful replay.
- Replay unavailable is produced for replay failure, a missing model, asset or Checkpoint, a hash mismatch, a Control_History Gap, or no overlap between replayed and recorded Step_Index values (Requirement 22.10).
- User-facing text describes tolerance-checked reproduction. NAVTRACE makes no claim of bit-identical replay across platforms (Requirements 22.12 and 32.9).

The replay must also reproduce every input the original applied. The built-in profiles apply only `ctrl`. Control_History stores `ctrl` and "any other applied inputs" per the Requirements glossary. Whether any other input (for example `mocap` or `xfrc_applied`) is used by the built-in examples remains a check for the built-in example batch, since the Batch 1A model used only `ctrl`.

### Exporter and Package Importer (Requirements 24, 25)

**Status: planned, not built in v0.1.**

```python
class Exporter:
    def export(self, incident_id: str, dest: Path) -> ExportResult: ...   # reports path and size
class PackageImporter:
    def open(self, package: Path) -> PackageOpenResult: ...
```

The package holds only files accepted by the Importer and files generated by NAVTRACE in documented formats. Scripts, binaries, shared libraries and plugins are excluded and the exclusion is recorded (Requirements 24.2, 24.3). A Partial incident exports with its Partial status and missing items (Requirement 24.5). `package.json` records the MuJoCo version, operating system and CPU architecture of the original record so that a replay elsewhere can decide whether it is a Same_Environment (Requirement 24.6). Package import verifies Package_Format_Version, Model_Hash and each Asset_Hash, and re-applies the checks of Requirements 7 and 8 before allowing replay (Requirement 25). A package replayed in a different environment yields "Environment differs — comparison only" and never Matched (Requirement 25.6). Matched or Different is possible only in a Same_Environment (Requirement 25.7). Keeping package import in the MVP is a proposal *(OQ-12, pending user approval)*.

## Data Models

### On-disk layout

```
$XDG_DATA_HOME/navtrace/                 (default ~/.local/share/navtrace/, configurable; exact path OQ-11 residual)
├── settings.json
├── projects/<project_id>/
│   ├── project.json
│   └── model/                           # managed copies; derived.mjcf.xml for URDF with added actuators
└── incidents/<incident_id>/
    ├── incident.json
    ├── recording.npz
    └── model/                           # model and approved assets copied for self-contained replay
exports default to ~/navtrace-exports/   (configurable)
```

### Project record (`project.json`)

```json
{
  "schema_version": 2,
  "project_id": "uuid",
  "name": "string",
  "source": {"kind": "builtin|import", "example_id": "nominal|robust|incident|null",
             "main_model_file": "model/robot.xml", "format": "MJCF|URDF"},
  "model_identity": {"model_name": "string", "model_hash": "sha256:...",
                     "asset_hashes": {"assets/wheel.stl": "sha256:..."}},
  "derived_model": {"present": false, "file": null,
                    "injected_actuators": [], "confirmed_left_joint": null,
                    "confirmed_right_joint": null, "wheel_radius_m": null,
                    "wheel_separation_m": null, "actuator_limits": null},
  "control_profile": {"kind": "differential_drive|actuator_test|passive", "config": {}},
  "import_status": "ready|failed|not_imported",
  "supported_features": {"control_profiles": [], "detectors": []},
  "mujoco_version": "3.x.y",
  "incident_ids": ["uuid"]
}
```

### Incident metadata (`incident.json`)

An Incident holds an ordered list of Trigger_Records (Requirement 31.13). The detector fields that were top-level in the earlier draft move into each Trigger_Record.

```json
{
  "schema_version": 2,
  "incident_id": "uuid",
  "run_id": "uuid",
  "project": {"project_id": "uuid", "name": "string"},
  "model_identity": {"model_name": "string", "model_hash": "sha256:...",
                     "asset_hashes": {"path": "sha256:..."},
                     "derived_model": {"present": false, "injected_actuators": []}},
  "environment": {"mujoco_version": "3.x.y", "cpu_arch": "x86_64", "os": "Linux"},
  "step_convention": "state k is after k steps; ctrl row k is applied at state k and produces state k+1; measurement row k is state k",
  "simulation_config": {"timestep": 0.002, "integrator": "RK4|Euler|implicit|implicitfast",
                        "options": {}, "state_signature": "mjSTATE_INTEGRATION"},
  "run_configuration": {},
  "trigger_records": [
    {"index": 0, "kind": "detector|timeout|runtime_error",
     "detector_id": "A", "report": "Possible robot stall",
     "threshold": {"command": 0.05, "movement": 0.02}, "duration_s": 2.0,
     "severity": "Critical", "sim_time": 12.34, "sim_step": 6170}
  ],
  "first_trigger_step": 6170,
  "windows": {"nominal_pre_event_s": 20.0, "actual_pre_event_s": 20.6,
              "nominal_post_event_s": 10.0, "actual_post_event_s": 10.0},
  "replay_start_checkpoint": {"sim_step": 5140, "sim_time": 10.28, "array": "checkpoint_0"},
  "checkpoints": [{"sim_step": 5140, "sim_time": 10.28, "array": "checkpoint_0"}],
  "capture_status": "Complete|Partial|Failed",
  "capture_end_reason": "post_window_complete|run_ended|restart|stop|worker_failure",
  "missing_items": [],
  "gaps": [{"type": "TELEMETRY|CONTROL_INPUT|STATE_CHECKPOINT",
            "missing_seq": [0, 0], "missing_steps": [0, 0],
            "affects_replay": false}],
  "worker_exit": {"exit_code": null, "signal": null,
                  "exit_message_received": true, "last_step_received": 9170,
                  "last_step_by_type": {"CONTROL_INPUT": 9170}},
  "replay_availability": "Available|Unavailable",
  "replay_unavailable_reason": null,
  "event_log": [{"sim_time": 0.0, "level": "Info|Warning|Critical", "text": "string"}],
  "recording_arrays": {
    "telemetry_columns": ["sim_step", "sim_time", "base_x", "base_y", "base_yaw",
                          "lin_vel", "ang_vel", "joint_qpos", "joint_qvel", "contacts"],
    "control_history_key": "ctrl_per_step",
    "checkpoint_keys": ["checkpoint_0"]
  }
}
```

### Numerical recordings (`recording.npz`)

- `telemetry`: 2-D float64 array at the documented sample rate (50 Hz proposed), columns as listed in `telemetry_columns`. A row with `sim_step` = k holds measurements of state k.
- `ctrl_per_step`: 2-D float64 array, one row per physics step from the Replay_Start_Checkpoint step to the end of the evidence, `[sim_step, ctrl_0 ... ctrl_n-1]`. The row with `sim_step` = k is the control applied at state k, which produces state k+1 (Requirement 18.2).
- `checkpoint_<k>`: 1-D float64 state vectors from `mj_getState` with `mjSTATE_INTEGRATION`, one per Checkpoint in the Retained_Window. A Checkpoint with `sim_step` = k is state k, the state after k steps.

Rolling_Buffer memory bound: 100 MB as a configurable safety limit, marked pending (D3). Batch 1B measured 0.33 MB (tiny model) and 26.3 MB (500-body model) at the default rates, so the bound is not normally reached.

**Buffer-limit behaviour (D4, Requirement 17.10).** If the bound is reached, the recorder shortens the retained window to start at a later Checkpoint. The incident is Partial, records the shortened pre-event duration and the reason, and Replay_Availability stays Available from that later Checkpoint, labelled "partial replay", because the Control_History from that Checkpoint is gap-free. The Replay_Start_Checkpoint stored is then the later one, not the one required by Requirement 32.3.

### Hashes and package format

`Model_Hash` and `Asset_Hash` are SHA-256 of exact file bytes, written `sha256:<hex>`. `Package_Format_Version` is an integer (1 for this release).

### Incident_Package layout

```
incident-<id>.navtrace.zip
├── package.json      # Package_Format_Version, mujoco_version, hashes, Capture_Status, exclusions, replay metadata
├── incident.json
├── recording.npz
└── model/            # main model and approved assets only
```

## Feasibility

Requirement 36 requires Batch 1A to complete before any recorder, incident capture or replay implementation starts. Batch 1B investigations run separately. Both use only Approved_Dependencies and install nothing before the user approves the first implementation batch (Requirements 35.6 and 36.9). This section describes what the prototypes must show. It does not implement them.

### Pinned MuJoCo version

Batch 1A pins exactly one MuJoCo release (the latest stable 3.x when Batch 1A begins) and records the exact version string in its report. All of Batch 1A and Batch 1B run against that one version. The same string is stored in every incident under `environment.mujoco_version`.

### Batch 1A: essential replay prototype

| Step | Action |
| --- | --- |
| 1 | Pin the MuJoCo version and record the platform (OS, CPU architecture, Python, NumPy). |
| 2 | Write a tiny MJCF differential-drive model with two wheel actuators and a blocking wall. |
| 3 | Run it in an original process with a scripted control sequence and record `ctrl` at every step. |
| 4 | Capture an `mjSTATE_INTEGRATION` Checkpoint at step 0 and every 1.0 s of simulated time. |
| 5 | Record measurements (base pose, velocities, joint positions) at every step for comparison, and continue past a chosen "trigger" step through a post-event period. |
| 6 | Select the Replay_Start_Checkpoint by the retention rule for a 20 s nominal window, and save the retained checkpoints, controls and measurements to disk as JSON and `.npz`. |
| 7 | Terminate the original process. |
| 8 | In a fresh process, load the files, compile the model, and restore the Replay_Start_Checkpoint with `mj_setState`. |
| 9 | Step MuJoCo applying the recorded controls in order, and record replayed measurements. |
| 10 | Compare replay with the original per signal (maximum difference, RMS, first step beyond tolerance) and write a report with the observed drift, the limitations found and the pinned version. |

Variants to include in the same prototype: a checkpoint-restore with the warm-start part removed (to confirm the signature matters), a replay starting at a later Checkpoint, and a replay run with different thread settings if the model uses multithreading.

**Results that would establish feasibility.** On the same machine, the replayed measurements match the original within the Replay_Tolerances (position 1e-6 m, angles 1e-6 rad, velocities 1e-5, time 1e-9 s) over the whole window, ideally exactly. Drift does not grow without bound over a 30 s window. The report lists every state input that had to be captured.

**Batch 1A result (accepted by the user at Checkpoint 2, 1 December 2026).** All 11 Batch 1A tasks are complete. The findings are:

- Replay from a saved checkpoint, in a fresh process after the original process ended, reproduced the original measurements with exactly zero drift in every tested case.
- A checkpoint captured without the warm-start part (`mjSTATE_FULLPHYSICS`) drifted from later checkpoints and became Different in a 60 s contact-heavy run. `mjSTATE_PHYSICS` excludes time. `mjSTATE_INTEGRATION` therefore stays the Checkpoint signature.
- The spike's replay child rejected a MuJoCo version mismatch before stepping. The production behaviour for an environment difference is different, as stated in the Replay Engine section.
- The result holds on the tested machine, for the tiny model, in one environment. It is not evidence of cross-platform replay or of feasibility for general models, and NAVTRACE makes no such claim (Requirement 36.10).
- Batch 1B is the only approved next step. Recorder, capture and replay implementation does not start until the user approves it after the Batch 1B report (Requirement 36.11).

**What failure would have meant (retained for reference).** If the replay had exceeded tolerance, the Requirement 36.8 stop rule applies: NAVTRACE stops and the user decides before more implementation. Likely causes and the decision they would raise:

- Missing state (warm-start, user data, mocap or externally applied forces): widen the captured state or the Control_History definition.
- Nondeterminism from multithreading or the integrator: restrict configuration or tighten the replay environment.
- Chaotic divergence after contact: shorten the replay window, take checkpoints more often, or relax tolerances, which changes the product promise.
- Fundamental infeasibility: replay would become telemetry viewing only, which would change the product.

### Batch 1B: separate investigations

| Investigation | What is measured | Expected result that establishes feasibility | What failure would mean |
| --- | --- | --- | --- |
| Representative URDF import | Compile a URDF with meshes and `package://` style paths; list joints and links | URDF loads with joints and meshes recognised | URDF support narrows or is dropped (OQ-1, OQ-2) |
| STL and OBJ meshes | Load each format with the pinned version, with relative paths inside the Project_Directory | Both load and compile; unsupported cases give clear errors | Support only the passing format and update Requirement 7 |
| `mjSpec` actuator addition | Add two velocity actuators to an in-memory URDF spec, recompile, drive it, write the derived MJCF, recompile that | Derived model drives identically to the in-memory model; originals untouched | Requirement 33.11 applies: user chooses fallback F1, F2 or F3 |
| Rolling_Buffer memory | Memory for 20 s of 50 Hz telemetry, every-step controls and 1 s checkpoints, for the built-in models and one larger model | Within the 100 MB proposal and the 1.5 GB total (Requirement 27.4) | Shrink telemetry rate, window or checkpoint size; revise OQ-7 |
| Recording overhead and pacing | Message rate, queue stalls and real-time factor on the Reference_Machine at real-time pacing | Within 10 percent of real time for models the machine can sustain (Requirement 13.3), with no stall from control or checkpoint queues | Raise queue bounds, batch the framing of CONTROL_INPUT, or lower rates |
| Worker-crash evidence | Kill the worker (signal and abnormal exit) mid-Run and measure tail loss, exit code or signal capture, and the Partial incident | Received messages preserved; exit status recorded; Partial incident saved and replayable up to the last received step | Evidence loss larger than acceptable would require smaller write batches or a different IPC mechanism |

Each investigation reports its result, measured values and unresolved limitations to the user (Requirement 36.7).

## Correctness Properties

**Status: partly built.** Only Properties 3 and 4 have property tests in v0.1. The other properties are planned, not built.

*A property is a characteristic or behavior that should hold true across all valid executions of a system—essentially, a formal statement about what the system should do. Properties serve as the bridge between human-readable specifications and machine-verifiable correctness guarantees.*

The properties below come from the acceptance-criteria prework. Property reflection merged the following overlaps: the four-outcome comparison (Property 17) is separated from the environment-difference replay behaviour (Property 23) because one is pure comparator logic and the other concerns the Replay_Process decision to proceed; the two clamping criteria (12.3, 12.4) form one property; Detector_A, B and C trigger rules form one property; the three retention and checkpoint-selection criteria form one property; capture status and replay availability form one property; gap detection and its replay consequences form one property. The serialise round-trip and the export and import round-trip are kept separate because they exercise different code and both are required (Requirements 26.4 and 25.6). Criteria about UI appearance, architecture, infrastructure wiring and performance are verified by example, smoke and integration tests instead.

How these properties are verified is described in the Testing Strategy. Each is verified by pytest. Hypothesis is used only if the user later approves it.

### Property 1: Incident serialise round-trip

*For any* valid Incident object (including any number of Trigger_Records, Gaps and Checkpoints), saving it to the Incident_Store and loading it back SHALL produce an equal Incident object, with Simulation_State snapshots and Control_History equal value-for-value.

**Validates: Requirements 26.4, 26.2, 18.8**

### Property 2: Export and import package round-trip

*For any* Incident with Replay_Availability Available, exporting an Incident_Package and importing it SHALL produce an Incident with equal metadata, equal Model_Hash and Asset_Hashes, equal Control_History and equal Simulation_State snapshots.

**Validates: Requirements 25.6, 24.1**

### Property 3: Path confinement

*For any* asset reference, the Importer SHALL accept it only if it is relative and its fully resolved path lies inside the Project_Directory, and SHALL reject and record every absolute reference, every parent-directory traversal leaving the Project_Directory and every symbolic link whose target resolves outside it.

**Validates: Requirements 8.1, 8.2, 8.3, 8.4**

### Property 4: Forbidden content is rejected

*For any* import containing a Python or shell script, an executable binary, a shared library, a plugin declaration, an MJZ archive, a DTD declaration or an XML external-entity declaration, the Importer SHALL reject that item or the import, record the reason, and execute nothing.

**Validates: Requirements 7.6, 7.7, 7.8, 7.10, 8.5**

### Property 5: Import-limit enforcement

*For any* import whose file size, file count, include depth, mesh count or model complexity exceeds a configured Import_Limit, the Importer SHALL reject the import and report the exceeded limit, its limit value and the measured value.

**Validates: Requirements 8.6**

### Property 6: Control commands stay within limits

*For any* requested command, configured bound and model control range, the Actuator_Test_Profile SHALL apply a value inside both the configured bound and the model control range; and *for any* Waypoint_Follower output, the Differential_Drive_Profile SHALL command linear and angular speeds within the configured maximums.

**Validates: Requirements 12.3, 12.4**

### Property 7: Detector triggers exactly when its condition holds

*For any* telemetry window and Detector configuration, Detector_A SHALL trigger iff the commanded linear speed stays above the command threshold while Measured_Movement stays below the movement threshold for the configured duration; Detector_B SHALL trigger iff the selected contact measurement stays above the contact threshold for the configured duration; and Detector_C SHALL trigger iff its configured yaw-rate, oscillation or direction-change limit is exceeded for the configured duration.

**Validates: Requirements 16.2, 16.3, 16.5**

### Property 8: Rolling buffer retention and replay start selection

*For any* sequence of Checkpoints and Control_Input records and any current time `t`, the Rolling_Buffer SHALL discard only entries with Step_Index earlier than the latest Checkpoint at or before `t` minus the Pre_Event_Window, SHALL keep every control entry from that Checkpoint to the current step, and SHALL stay within the documented memory bound. *For any* trigger time, the Replay_Start_Checkpoint SHALL be the latest Checkpoint at or before the trigger time minus the Pre_Event_Window, or the Step_Index 0 Checkpoint if none exists, and the retained pre-event duration SHALL exceed the nominal window by less than one Checkpoint_Interval.

**Validates: Requirements 17.1, 17.2, 17.9, 32.2, 32.3, 32.4, 32.5, 32.7**

### Property 9: Queue policy per message type

*For any* stream of Worker_Messages offered to bounded queues of any size, CONTROL_INPUT and STATE_CHECKPOINT messages SHALL never be discarded (the producer stalls instead), and TELEMETRY messages SHALL be discarded (the newest, being offered) only when their queue is full, with the discarded Step_Index range recorded as a Gap.

**Validates: Requirements 29.3, 29.4, 29.5**

### Property 10: Gap detection

*For any* stream of Worker_Messages with any subset of messages removed, the Main_Process SHALL record a Gap for each missing Sequence_Number range per message type and each missing Step_Index range in CONTROL_INPUT, and SHALL record no Gap for a gap-free stream. *For any* Incident whose Retained_Window contains a CONTROL_INPUT or STATE_CHECKPOINT Gap, Capture_Status SHALL be Partial, Replay_Availability SHALL be Unavailable and the Gap SHALL be named.

**Validates: Requirements 29.7, 29.8, 29.9**

### Property 11: Message envelope and per-step control

*For any* simulated step range, every Worker_Message SHALL carry the type, run id, Sequence_Number and Step_Index; the Sequence_Number of each type SHALL start at 0 and increase by exactly 1 per Run; and exactly one CONTROL_INPUT SHALL exist for every simulation step. *For any* message whose run id is not the active Run, the Main_Process SHALL not add it to the Rolling_Buffer.

**Validates: Requirements 29.1, 29.6, 29.2, 13.11**

### Property 12: Evidence survives worker failure

*For any* message stream cut at an arbitrary step with no WORKER_EXIT message, the Main_Process SHALL raise a Critical Runtime_Error_Event and save an Incident that contains every message received before the cut, with Capture_Status Partial, the last received Step_Index and exit status recorded, no post-event evidence, and Replay_Availability Available through the last received step iff the Replay_Start_Checkpoint and a gap-free Control_History exist.

**Validates: Requirements 30.2, 30.3, 30.4, 30.6, 30.7, 29.11**

### Property 13: Capture status and replay availability

*For any* capture outcome, Capture_Status SHALL be Complete iff every intended item was saved, Partial iff metadata was saved with items missing (listed), and Failed iff metadata could not be saved; and Replay_Availability SHALL be Available iff the model, approved assets, Replay_Start_Checkpoint and gap-free Control_History are present and every stored hash verifies, with the missing or mismatched item named otherwise.

**Validates: Requirements 18.3, 18.4, 18.5, 18.6, 18.7, 17.8**

### Property 14: Severity policy, incident grouping and recovery

*For any* sequence of Detector trigger and clear events with any mix of Severities, capture settings and Recovery_Hold, the system SHALL log Info and Warning events without creating an Incident unless capture is enabled for that Detector, SHALL create an Incident for a Critical trigger, SHALL add every capture-enabled trigger during an active capture window to the active Incident as a Trigger_Record ordered by Step_Index with the window end measured from the first Trigger_Record, and, once the window has ended, SHALL decide on each further capture-enabled trigger as follows: a Genuinely_Different_Detector (identity differs from every Contributor_Detector of the previous Incident) SHALL create a new Incident even while a contributor has not recovered; a Contributor_Detector SHALL create a new Incident only after staying cleared for the Recovery_Hold with no window active, and otherwise SHALL create no Incident and write an event log entry only. A new Incident SHALL select its Replay_Start_Checkpoint and Retained_Window independently of the previous Incident.

**Validates: Requirements 31.1, 31.2, 31.3, 31.4, 31.5, 31.6, 31.7, 31.8, 31.9, 31.11, 31.12, 31.13, 31.14, 31.15, 31.16, 31.17**

### Property 15: Goal completion by control profile

*For any* trajectory and Control_Profile without a Runtime_Error_Event, a Differential_Drive Run SHALL end Completed iff the base stays within the Goal_Tolerance of the final waypoint for the Dwell_Period before the limit, and SHALL raise a Timeout_Event at Warning and end Timed Out (neither Failed nor Completed) iff the limit is reached first; an Actuator_Test or Passive Run SHALL end Completed exactly when the configured duration or step count is reached and SHALL never raise a Timeout_Event or end Timed Out. *For any* Run that ends Timed Out, every Incident captured during the Run SHALL keep the Capture_Status and Replay_Availability of its own capture.

**Validates: Requirements 34.1, 34.3, 34.4, 34.5, 34.6, 34.7, 34.8, 16.6, 14.5, 14.7, 14.8, 14.9, 14.11**

### Property 16: Lifecycle transitions and Restart

*For any* sequence of Start, Pause, Resume, Stop and Restart commands, the displayed Simulation_Status SHALL always be exactly one of the ten valid statuses (including Timed Out) following the allowed transitions; and *for any* Restart, including one issued during an active capture, the in-progress Incident SHALL be finalised as Partial with the reason "Restart" before reset, the old Run SHALL close as Terminated, and the new Run SHALL have a new run id, an empty Rolling_Buffer, the original initial conditions and a reset controller state, without restoring any Incident Checkpoint.

**Validates: Requirements 13.6, 13.7, 13.8, 13.9, 13.10, 13.11, 13.12, 14.1**

### Property 17: Comparison result reflects environment and tolerances

*For any* pair of replayed and recorded trajectories, any recorded and replaying environment, and the Replay_Tolerances (position 1e-6 m, joint angle 1e-6 rad, yaw 1e-6 rad by wrapped difference, linear and angular velocity 1e-5, simulation time 1e-9 s), the Replay_Comparator SHALL return exactly one of four outcomes: Replay unavailable if the evidence is missing or incompatible; otherwise "Environment differs — comparison only" if the MuJoCo version, operating system or CPU architecture differs, regardless of the size of the differences; otherwise Matched iff every compared signal stays within its tolerance at matching Step_Index values, and Different, naming each exceeding signal, if not. Whenever a replay ran, it SHALL report for each signal the maximum absolute difference, the root-mean-square difference and the first Step_Index exceeding tolerance. *For any* two yaw values differing by a multiple of 2 pi, the yaw difference SHALL be zero.

**Validates: Requirements 22.1, 22.2, 22.3, 22.4, 22.5, 22.6, 22.7, 22.9, 22.10, 25.6, 25.7**

### Property 18: Replay from a fresh process reproduces the record

*For any* scripted control sequence run on a small MuJoCo model on the same machine and MuJoCo version, saving the Replay_Start_Checkpoint and Control_History, restoring the checkpoint with `mjSTATE_INTEGRATION` in a fresh process and replaying the controls in order (control row k applied at state k) SHALL give measurements within the Replay_Tolerances of the original at every Step_Index, with Comparison_Result Matched; and a replay started from a Checkpoint later than the Replay_Start_Checkpoint SHALL be labelled a partial replay. This property is verified only on the machine and MuJoCo version that ran the test and makes no claim about other environments.

**Validates: Requirements 21.2, 21.3, 21.12, 21.13, 23.4, 36.10**

### Property 23: Environment difference never fails replay by itself

*For any* stored Incident whose model compiles in the replaying MuJoCo version and whose Checkpoint length equals the `mj_stateSize` of that compiled model for `mjSTATE_INTEGRATION`, a replay in an environment with a different MuJoCo version, operating system or CPU architecture SHALL step the recorded controls and SHALL report "Environment differs — comparison only" with the differing environment values and per-signal differences, and SHALL NOT report Matched, Different or Replay unavailable. *For any* Incident whose model fails to compile or whose Checkpoint length differs from the state size, the result SHALL be Replay unavailable with the reason named.

**Validates: Requirements 21.11, 21.14, 22.7, 22.8, 22.10, 23.5**

### Property 19: Hash verification detects tampering

*For any* packaged file whose bytes differ from the stored hash, the Package_Importer SHALL set Replay_Availability Unavailable and name the file; and *for any* untampered package with a supported Package_Format_Version, verification SHALL pass; and *for any* unsupported version it SHALL reject the package stating the found and supported versions.

**Validates: Requirements 25.1, 25.2, 25.3**

### Property 20: Incident-library filtering

*For any* set of saved Incidents and any combination of Project, date-range, Detector and Severity filters, the Incident_Library SHALL list exactly the Incidents matching every applied filter, and SHALL list all Incidents when the filters are cleared.

**Validates: Requirements 19.2, 19.3**

### Property 21: Malformed stored data is reported, not fatal

*For any* set of stored Incidents in which some metadata or recording files are malformed or truncated, loading SHALL report each damaged Incident as unreadable with the file name and reason, and SHALL still list every readable Incident.

**Validates: Requirements 26.3**

### Property 22: Differential-drive compatibility gate

*For any* compiled model and URDF actuator-addition inputs, the Differential_Drive_Profile SHALL be offered iff a left and a right wheel actuator exist, both wheel joints are developer-confirmed, wheel radius and wheel separation are positive, actuator limits are given and the recompiled model validates; otherwise only the Passive_Profile SHALL be offered, and the original and managed model files SHALL remain byte-identical.

**Validates: Requirements 33.3, 33.4, 33.5, 33.6, 33.7, 33.9, 11.3**

## Error Handling

- **Import rejections** are data, not exceptions. Each stage returns structured reasons to the Preflight_Report, which always states `ready_to_simulate` (Requirement 10.5). The trust warning never uses "sandboxed", "isolated" or "secure".
- **MuJoCo compile failure** shows a human-readable message naming the file, element or line, and a suggested next step, with the raw MuJoCo text as secondary detail (Requirement 9.3). Internal errors show a summary with the stack trace as secondary detail (Requirement 9.4).
- **Worker exit or stall** raises a Critical Runtime_Error_Event. The Main_Process drains received messages, records exit code or signal, last Step_Index and whether WORKER_EXIT arrived, saves a Partial or Failed Incident, sets Simulation_Status Failed and keeps the UI operable (Requirements 14.6, 27.6, 30).
- **Queue pressure.** Full TELEMETRY queues drop the newest message and record a Gap (D6). Full CONTROL_INPUT or STATE_CHECKPOINT queues stall the worker. They never drop messages (Requirement 29).
- **Gaps in control or checkpoint streams** inside a Retained_Window make the Incident Partial and Replay_Availability Unavailable, with the Gap named (Requirement 29.9).
- **Capture failures** degrade to Partial or Failed with missing items listed (Requirement 18.4, 18.5).
- **Run limit reached.** A Differential_Drive Run that reaches its limit before the goal ends Timed Out, with a Warning Timeout_Event, the limit reached and the distance from the final waypoint. This is not an error state, and it does not alter any captured Incident (Requirements 14.7 to 14.11).
- **Restart during capture** finalises the Incident as Partial with reason "Restart" before reset (Requirement 13.10).
- **Replay failure.** Unavailable incidents are declined with the missing items. A stored model that fails to compile, or a Checkpoint whose length differs from the compiled model's state size, gives Comparison_Result "Replay unavailable" with the reason. A Replay_Process that dies is reported the same way. A different MuJoCo version, operating system or CPU architecture alone is not an error: the replay runs and the result is "Environment differs — comparison only" (Requirements 21.10, 21.11, 21.14, 22.7, 22.10).
- **Corrupt incident on disk** is reported unreadable with file name and reason. Other incidents keep listing (Requirement 26.3).
- **Package problems.** Unsupported Package_Format_Version, hash mismatch or failed import checks reject or mark the package Unavailable, naming the cause (Requirement 25).
- **Storage failure** while saving an Incident sets Capture_Status Failed and notifies the developer (Requirement 18.5).

## Testing Strategy

### Approach

All tests run with **pytest alone**. Hypothesis is optional and is not required to run any test (Requirement 35.4). httpx is used only in tests, for the Local_Service API (Requirement 35.2). No dependency outside the Approved_Dependencies is added.

**Test directories (Requirement 35.8 and 35.9).** pytest is configured with its base temporary directory at `.tmp/pytest` inside the project, and tests use `tmp_path` under it. Tests write no file outside the project directory and never touch the real data directory. The file `.tmp/.gitkeep` is tracked, and `.gitignore` ignores the rest of `.tmp/` once Git is initialised. Tests that need other environment values for the comparator use synthetic environment records rather than a second MuJoCo installation.

Properties 1 to 22 stay defined as universal statements. Until the user approves Hypothesis, each property is verified by one pytest test with two parts:

1. **Fixed examples.** `pytest.mark.parametrize` over hand-written inputs, including the edge cases that matter (empty streams, boundary values, a Run younger than the pre-event window, a gap at the first and last step, a symlink pointing outside the directory). Every round-trip and invariant requirement has at least one such test (Requirement 35.5).
2. **Seeded generated cases.** A loop over at least 100 cases drawn from `random.Random(seed)` in the standard library, with a fixed seed and the seed printed on failure, so a failing case can be reproduced. A small shared helper module holds the generators (message streams, checkpoint lists, telemetry windows, directory trees, incident objects).

If the user later approves Hypothesis, the generators can be swapped for Hypothesis strategies with no change to the property statements. The tag on each test stays the same.

Each test carries a comment tag: `# Feature: navtrace, Property <n>: <property text>`.

### Property verification map

| Property | Test target | Needs MuJoCo |
| --- | --- | --- |
| 1, 2, 21 | Incident Store save and load, Exporter, Package_Importer on synthetic Incidents | No |
| 3, 4, 5 | Importer stages on generated directory trees and XML | No (compile stage excluded) |
| 6, 15 | Control profiles and goal evaluation on synthetic trajectories | No |
| 7 | Detector evaluate over synthetic telemetry windows | No |
| 8 | Rolling_Buffer and Replay_Start_Checkpoint selection over synthetic checkpoint lists | No |
| 9, 10, 11 | Message receiver and bounded-queue model with scripted producers | No |
| 12 | Receiver and Flight_Recorder with a stream cut at generated steps | No |
| 13, 14, 16 | Capture, grouping and lifecycle state machines driven by generated event sequences | No |
| 17, 19, 20, 22 | Comparator (four outcomes, synthetic environment records, wrapped yaw), hash verification, library filter, URDF gate | No (22 uses a tiny URDF fixture) |
| 23 | Replay_Process decision logic for environment differences, compile failure and state-size mismatch, using a faked version string and a tampered Checkpoint length | Yes for one real case, otherwise No |
| 18 | Same-machine replay of scripted controls in a fresh process on the tiny Batch 1A model | Yes, kept to a small number of cases because each costs a process start |

Detector, buffer, receiver and recorder tests use synthetic records and a fake worker, so they run without MuJoCo and stay fast.

### Example, integration and smoke tests

- **Built-in examples (Requirements 2 to 5).** Nominal completes with zero Incidents. Robust completes with zero Incidents, no Critical trigger, collision detection enabled, and peak contact below the Detector_B threshold. Incident_Example triggers Detector_A at Critical and produces a Complete, Available Incident. Two runs of one example agree on Incident count, triggering Detectors and trajectories within tolerance.
- **Critical acceptance test (Requirement 23).** Save an Incident, terminate the worker, load and replay the Incident, and confirm the Comparison_Result. Repeat after closing and relaunching the app. Confirm the Incident_Example replays Matched on the recording machine and version (Requirement 23.4), and that a replay with a changed recorded environment value reports "Environment differs — comparison only" (Requirement 23.5).
- **Worker crash.** Kill the real worker mid-Run with a signal and confirm the Partial Incident, exit status and UI responsiveness (Requirements 27.6, 30).
- **Protocol smoke tests.** The documented message layout, queue bounds and gap rules exist (Requirement 29.12). The Local_Service binds only to 127.0.0.1 (Requirement 28.1).
- **Importer integration.** Real MJCF and URDF fixtures, STL and OBJ meshes, original files unmodified (content, permissions, modification time), managed copy used for Runs (Requirements 28.9 to 28.11).
- **Lifecycle.** Start, Pause, Resume, Stop and Restart through the API, including Restart during a capture.
- **Responsiveness (Requirement 27, OQ-8).** Control response under 500 ms, live refresh at least 5 Hz, real-time rate within 10 percent for models the machine can sustain (the achieved factor is always shown), combined memory under 1.5 GB, measured on the Reference_Machine. These are measurements, not properties.
- **Dependency and scope smoke test.** The project declares only the Approved_Dependencies and contains no Podman, pip-audit, Trivy or GitHub Actions files (Requirements 35.1, 35.7).
- **UI checks.** Welcome_Screen content, the "observed condition, cause not determined" wording and the absence of "sandboxed", "isolated" and "secure" wording use DOM or text assertions.

## Unresolved Technical Questions

Resolved by the user and incorporated: Replay_Tolerances and cross-environment comparison (OQ-19, Checkpoint 2), replay start (OQ-6), web architecture (OQ-10), storage and managed copies (OQ-11 apart from paths), Restart behaviour (OQ-14), incident grouping and recovery including Genuinely_Different_Detector handling (OQ-15), Info and Warning handling (OQ-16), error-event capture (OQ-17), goal completion and Timeout_Event wording (OQ-18), Robust_Example contact semantics (OQ-21), Waypoint_Follower obstacle handling (OQ-22), per-step Control_History (OQ-7 part).

Resolved at Checkpoint 4 and incorporated: URDF workflow U1 (OQ-1, D1), mesh formats and `package://` P1 (OQ-2, D2), numeric placeholders accepted as configurable and pending (OQ-7, D3), buffer-limit behaviour (D4), URDF integrator (D5), telemetry drop-newest (D6), control transport and `last_step_received` (D7), wording corrections (D8), heartbeat 2 s pending real-worker verification (D9), tenth status Timed Out (OQ-24, D10).

Still open, with the design's current proposal:

1. *(Resolved at Checkpoint 4: URDF workflow U1, OQ-1.)*
2. *(Resolved at Checkpoint 4: binary STL, OBJ and `package://` P1, OQ-2.)*
3. **Measured_Movement for imported models (OQ-3).** Proposed: planar speed of a selected base body.
4. **Detector_C definitions and defaults (OQ-4) and Detector_A and B defaults (OQ-5).**
5. **Checkpoint_Interval, telemetry rate, Rolling_Buffer bound (OQ-7).** Accepted at Checkpoint 4 as configurable placeholders: 1.0 s, 50 Hz, 100 MB. Still marked pending.
6. **Message_Queue_Bound values and the worker heartbeat timeout.** Accepted at Checkpoint 4 as configurable placeholders (heartbeat 2 s). The heartbeat is verified when the real worker is built.
7. **Responsiveness numbers (OQ-8).** Wording of Requirements 13.3 and 27.3 corrected (D8); the numbers remain proposals.
8. **3D viewer in the MVP (OQ-9).**
9. **Package export and import in the MVP (OQ-12).**
10. **Numeric Import_Limits (OQ-13).**
12. **Project removal default (OQ-20).**
13. **Initial robot position for imported models (OQ-23).**
14. **Storage directory paths (OQ-11 residual).**
15. *(Resolved at Checkpoint 4, D10.)* **Tenth Simulation_Status "Timed Out" (OQ-24)** is confirmed as a deviation from the nine statuses in the product brief, with Timeout_Event at Warning and Critical incidents unaffected. A timeout during an open capture finalises that capture as Partial with the actual post-event duration.
16. **Applied inputs beyond `ctrl`.** Whether any built-in example uses `mocap` or `xfrc_applied`, which would need recording in Control_History. Checked in Batch 1A.
17. **Replay determinism limits.** Effect of multithreading, integrator choice and contact-heavy scenes on drift. Measured in Batch 1A.
18. **Tail loss on worker crash.** Measured in Batch 1B as tens of milliseconds with `multiprocessing.Queue`; accepted (D7). The size of any loss beyond `last_step_received` is unknown by design.
19. **Pinned MuJoCo version.** Chosen when Batch 1A starts and then fixed.
