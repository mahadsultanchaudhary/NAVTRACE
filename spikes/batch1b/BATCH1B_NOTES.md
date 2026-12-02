# Batch 1B notes (task 3.7, Requirement 36.7)

For your review at Checkpoint 4. Nothing here is applied to the design. Every number marked "proposal" needs your approval.

Sources: the six `*_findings.md` files and the `*_results.json` files in this folder. Where this note and a findings file differ, the findings file has the detail.

## 0. How to read the numbers

- One laptop (i5-7300U, 4 logical CPUs, 8.2 GB RAM, Linux), MuJoCo 3.17.0, numpy 2.5.5, Python 3.12.3.
- The IDE and a browser were running during every measurement, so these are "normal desktop load" numbers, not quiet-machine numbers. The 1-minute load average was between about 2 and 8 on 4 CPUs depending on the run. Memory figures were stable (spread about 0.1 MB). Timing figures were not: large-model timings vary about 10 percent, tiny-model as-fast timings about 25 percent, and crash tail-loss medians moved up to 2.5 times between two full suite runs.
- Two models were used for performance: the tiny differential-drive fixture and one synthetic 500-body model. No real robot model was measured.
- Nothing below is a claim about other machines, other MuJoCo versions or models in general.

## 1. Summary table

| # | Investigation | Result | Biggest caveat |
| --- | --- | --- | --- |
| 3.1 | URDF import | Works for one tiny fixture plus small variants. 0 actuators, root link welded to the world. | One fixture. |
| 3.2 | STL and OBJ | Binary STL and OBJ load. ASCII STL fails. MuJoCo does no path confinement. | Tiny generated meshes only. |
| 3.3 | Actuator addition via MjSpec | Demonstrated for this fixture and listed variants. | Only differential drive, only wheel axes along +/-y. |
| 3.4 | Buffer memory | 0.33 MB (tiny) and 26.3 MB (500-body) at defaults. Far under 100 MB. | One synthetic large model. |
| 3.5 | Overhead and pacing | Real time held on the tiny model. Not reachable on the 500-body model. Recording costs 83 percent of the tiny model's as-fast speed. | Desktop load, two models. |
| 3.6 | Worker crash | Evidence survives. Incidents are Partial and replay Matched 81 of 81. Tail loss is invisible in the stream. | Tiny model, as-fast stepping, synthetic trigger. |

All tests pass (see section 9).

## 2. URDF import (3.1)

**Result.** For `tiny_diffdrive.urdf` (base link, two continuous wheel joints, a fixed-joint caster, one binary STL visual mesh) and small edited variants, MuJoCo compiles it with `MjModel.from_xml_path` and with `MjSpec.from_file(...).compile()`, both with identical structure. 38 tests.

**Worked (this fixture and variants only).**
- Zero actuators (`nu == 0`). The `<transmission>` block is ignored without a warning.
- `continuous` joint becomes an unlimited hinge. `revolute` with `<limit>` becomes a limited hinge. `revolute` without `<limit>` loads as unlimited. A missing `<axis>` defaults to (1,0,0).
- `<mimic>` is honoured as a joint equality constraint, not ignored.
- A `<mujoco><compiler .../></mujoco>` block inside `<robot>` is honoured (`meshdir`, `discardvisual`, `fusestatic`).
- Visual geometry gets `contype=0`. Collision geometry collides. No floor is created.
- `floating`, `planar` and `prismatic` types load (smoke check only).

**Failed, with MuJoCo's own message** (same on both routes): malformed XML, missing mesh file, bad `meshdir`, unknown joint type, joint parent link missing, zero-length axis, moving link with zero mass or no inertia and no geometry, link cycle (message does not mention a cycle), `package://` and `file://` mesh paths.

**Behaviours that matter.**
1. The URDF root link is welded to the world with no free joint, and the base mass is lost. The robot cannot move. The fix works in memory: `fusestatic=False` plus adding a free joint to the base body (shown stepping 1500 steps, finite). The file on disk is not changed.
2. A derived MJCF string from `spec.to_xml()` still points to the mesh files. Loading it from another directory fails unless the mesh bytes are passed as `assets`.
3. MuJoCo does not confine mesh paths (absolute and `../` paths load). NAVTRACE must reject them first.
4. A second root link is not rejected. Its geometry silently becomes static world geometry.

**Not tested.** xacro, third-party URDFs, multiple trees, `<dynamics>`, mesh scale and OBJ inside URDF, real robot collision behaviour, other MuJoCo versions.

**Consequence for design.** The URDF path needs two in-memory edits (free base, actuators). Storing the derived model needs its mesh files too (see 4). The Importer needs its own check for a second root link.

**OQ affected.** OQ-1.

## 3. STL and OBJ loading (3.2)

**Result.** 79 tests on tiny generated meshes (cube, tetrahedron, open bowl, sphere), MJCF with relative paths.

**Loads.**
- Binary STL, including one whose header starts with "solid". Uppercase `.STL`/`.OBJ`.
- OBJ with vertices and triangles, with `vt`/`vn`, with quads and an n-gon (triangulated), with CRLF line endings, with negative indices, with several `o`/`usemtl` blocks (a missing `.mtl` is never opened).
- Relative paths in subdirectories, `meshdir` variants, file names with a space and a non-ASCII letter.
- `scale` including negative values.
- Size: STL with exactly 200,000 faces loads in 0.62 s. 99,904 faces: about 1.3 s. OBJ with 179,400 faces: 2.3 s. About 14 microseconds per face (single run each).
- From an asset dictionary (`from_xml_string` with `{name: bytes}`), no disk access.
- Collision works. A non-convex mesh collides as its convex hull (a sphere dropped into an open bowl rests on the rim).

**Fails.**
- **ASCII STL.** MuJoCo reports a face-count error "perhaps this is an ASCII file?".
- Empty STL, bad header, truncated STL, trailing bytes, face count 0 or over 200,000, NaN or infinite vertices.
- OBJ with face index out of range or 0, fewer than 4 vertices, coplanar vertices (flat quad), 1 micrometre cube, zero scale.
- Missing file, wrong `meshdir`.
- `.dae`, `.glb`, `.ply`, no extension: "no decoder found".
- MuJoCo chooses the decoder by file extension, not content. A wrong extension gives a misleading error.

**Silent acceptance (no warning).** Degenerate triangles mixed with valid ones, and a non-numeric `v` line in an OBJ. A preflight content check would be needed to catch these.

**Not tested.** OBJ over 180k faces, files of several MB, valid `.msh`, hfield and skin meshes, assets inside nested includes, case-sensitivity, Windows or macOS, other MuJoCo versions, memory use, mesh-versus-mesh contact.

**Consequence for design.** See section 5 (OQ-2 rules). Preflight must check extension against content, because MuJoCo's error is misleading.

**OQ affected.** OQ-2, OQ-13 (the 200-mesh limit and per-file size).

## 4. In-memory actuator addition (3.3)

**Result.** Demonstrated for this fixture and the variants below. 53 tests. The original URDF bytes, mtime and mode are unchanged.

**What worked.**
- Two velocity actuators added with `spec.add_actuator` on the confirmed wheel joints with developer-given radius, separation and limits. Recompile gives `nu == 2`.
- Missing, non-positive, NaN, string or bool inputs are rejected with a named field. Nothing is edited when inputs are invalid.
- Motion: forward 0.3 m/s for 2 s gave 0.54 m (about 90 percent of 0.60). Turn in place gave 1.7 of 2.0 rad (about 85 percent). Motion is 10 to 15 percent short of ideal because of servo lag, slip and caster friction.
- The derived MJCF string recompiles when the mesh bytes are supplied as assets. In-memory and derived model differ by at most 3e-9 m (position), 1.7e-8 rad (yaw), 1.8e-7 (yaw rate) over a 3.5 s scripted run. That is inside the approved tolerances, closest margin 1.8e-7 against 1e-5. Longer or contact-heavy runs were not tested.
- Replay of the derived model from a checkpoint reproduced the recorded measurements with difference 0, in the same process and in a fresh Python process (same machine and version only).
- Native MJCF actuators: not duplicated. Withheld when only one wheel is actuated or when the native actuators are torque motors.
- Per-wheel drive sign is needed. With one wheel axis flipped, a naive same-sign command spins the robot. The sign is computed from the axis in the base frame.

**Failed or withheld (compatibility gate).** Non-existent joint, fixed joint, same joint for both wheels, slide joint, ball joint, non-lateral wheel axis, left and right swapped, missing base body, missing mesh, malformed URDF. A URDF `floating` wheel joint does not compile at all. In each case only the Passive profile is offered. A failure after injection was tested only at helper level; no end-to-end input triggered it.

**New finding: `kv` and the integrator.** The URDF compiles with MuJoCo's default Euler integrator. With `kv=2` (the Batch 1A value) the actuated URDF blew up within 16 ms ("Nan, Inf or huge value in QACC"). Euler treats actuator damping explicitly, so `kv * timestep / wheel_inertia` must stay below about 1. The spike used `kv=0.2` (ratio 0.8) and rejects ratios of 1 or more. `kv=0.5` happened to run. With `implicitfast` and `kv=2` the model drove stably, but that was a single hand check, not a test.

**Not tested.** Any other URDF, four-wheel, Ackermann, omni or tracked layouts, wheel axes other than +/-y, forward axis other than base +x, limited wheel joints, `<mimic>` wheels, radius cross-checked against geometry, `forcerange` under load, other integrators and timesteps (beyond the one hand check), other MuJoCo versions.

**Consequence for design.**
- The derived MJCF string plus the mesh files must be stored with the Project and copied into every Incident, and the Run itself must compile that derived string (not the in-memory spec), so record and replay start from the same numbers.
- `project.json` and `incident.json` need extra fields: `base_body`, `wheel_signs`, `kv`, `in_memory_edits`, `asset_files`.
- Differential drive is offered only after the gate passes. Other layouts get Passive only.

**OQ affected.** OQ-1 (fallback), OQ-13 (actuator count).

## 5. Rolling-buffer memory (3.4)

**Result.** 25 tests. All values in MB (1 MB = 10^6 bytes), median of 3 fresh-process runs, defaults 20 s pre-event window, 1.0 s checkpoint interval, 50 Hz telemetry, control row every step at 500 steps/s.

| Stage | tiny | 500-body model |
| --- | --- | --- |
| Idle (imports only) | 52.2 | 52.2 |
| Model loaded | 55.5 | 66.8 |
| Stepping, no recording | 56.4 | 70.8 |
| Recording, steady state | 56.9 | 97.4 |
| Peak during capture | 58.0 | 189.0 |
| After capture released | 58.0 | 109.1 |
| Buffer itself (numpy) | 0.33 | 26.30 |

- The large buffer is 26 percent of the 100 MB proposal. It would reach 100 MB at about 79 s of pre-event window.
- Capture adds 91.6 MB over steady state for the large model: frozen copy 26.2, post-event arrays 12.5, and a 53.8 MB transient while saving (the saved file is 38.6 MB). The transient comes from concatenating pre and post parts; saving them as separate arrays would avoid part of it (inferred, not measured).
- **Checkpoint size does not dominate.** The 41.7 KB checkpoint is 1.0 MB of the 26.3 MB total. Controls (200 actuators at 500 Hz) are 16.8 MB and telemetry is 8.5 MB. Changing the checkpoint interval barely changes the total. A model with a large state and few actuators could behave differently. That case was not measured.
- After release RSS stays 11.7 MB above steady state (allocator, not investigated).
- Retention rule verified at 11 step indices including exact boundaries. The retained span was 20.998 s (window plus up to one interval).

**Behaviour when the buffer limit is hit (my choice, needs your approval).** Rings are sized once. If the nominal span does not fit, the oldest data up to the next checkpoint is dropped (control, telemetry and checkpoints together), so the buffer is always one checkpoint plus every control row after it. The capture then records the shortened pre-event duration, sets **Capture_Status Partial** naming "pre-event window shortened by memory bound", and keeps **Replay_Availability Available** from the later checkpoint, labelled a partial replay (Req 21.13). If even one interval does not fit, that minimum is kept and `bound_exceeded` is set, so the bound is not honoured. The alternative is to mark replay Unavailable. The bound covers the rolling buffer only, not the capture copies.

**Not covered.** Real message objects in the receiver, the worker's memory (see 6), FastAPI and browser, models with many contacts, sensors or meshes.

**Consequence for design.** Keep 100 MB as a safety limit. The 1.5 GB total (Req 27.4) is met by a wide margin for these two models: worker 72.6 plus main 123.3 at the large-model capture peak, about 196 MB, excluding FastAPI, uvicorn and the browser.

**OQ affected.** OQ-7, OQ-8 (memory), OQ-13.

## 6. Recording overhead and real-time pacing (3.5)

**Result.** 17 tests, 5 slow. Worker in a `spawn` process, design queue bounds, receiver threads in the main process.

**Recording overhead, as-fast mode, median steps per second.**

| Mode | tiny | overhead | 500-body | overhead |
| --- | --- | --- | --- | --- |
| No recording | 16,700 | | 463 | |
| Extraction only, nothing sent | 12,610 | 24% | 438 | 5% |
| One control message per step (K=1) | 2,797 | **83%** | 352 | 24% |
| Batches of 10 rows (K=10) | 5,176 | 69% | 456 | about 2% (noise) |
| Batches of 50 rows (K=50) | 6,156 | 63% | 428 | 8% (noise) |

- For the tiny model the cost is message handling (about 20 microseconds per pickled message regardless of size up to 8 KB), not data extraction. Batching cuts it.
- Polling the command queue every step halves the tiny model's no-recording speed (16,700 against 33,550 with a poll every 50 steps). Not measured together with recording, and only 1 and 50 were tried.

**Real-time pacing (Req 13.3: within 10 percent, 5 s intervals, 60 s runs, K=1 recording).**
- Tiny model: factor 1.0000, worst interval deviation 0.05 percent, 3 of 3 runs. Worker used about half a core.
- 500-body model: **cannot keep real time**. 0.68 to 0.74 overall with recording, drifting from about 0.85 early to about 0.6 late. Even with no recording as-fast it reaches only 0.93 (0.82 to 1.01). I did not find the cause of the drift. Req 13.3 says "when the Reference_Machine can sustain that rate", so this is not a violation, but the UI must show the achieved factor.

**Queues.**
- Normal consumer: no stall and no drop in any run (45+ runs).
- Slow consumer (tiny, as fast): the worker blocked 3.7 to 4.2 s on the full control queue. All 12,000 control rows and 24 checkpoints still arrived with no gap. 274 to 379 of 1,200 telemetry messages were dropped and every drop was detected as a gap mapped to a step range.
- Queues held at their bounds: the control queue fills first (4,096 steps, 8.2 s of simulated time). Worker memory rose 1 MB (tiny) to 9.4 MB (large). Telemetry and checkpoint bounds are never reached together with it.
- A trailing telemetry drop is only visible when a later message arrives. Compare counts with `seq_sent` in WORKER_EXIT to close this.

**Responsiveness.**
- Command to acknowledgement (PAUSE, RESUME, STOP): worst case 16 ms in 198 samples, against the 500 ms target. Not measured: the hop to a browser.
- Main-thread timer lateness under full-rate traffic: mean under 0.7 ms, worst single tick 28 ms (tiny, as fast, K=1). No FastAPI, WebSocket or browser traffic was running.

**Not covered.** Receiver detectors or capture logic during streaming, a faster transport, contact-heavy models, real-time runs shorter or longer than 60 s, why the large model slows over time.

**Consequence for design.**
- Telemetry drops the **newest** sample, not the oldest as the design says, because `multiprocessing.Queue` cannot remove queued items. Gap detection is unaffected. Drop-oldest needs a different transport.
- **The queue bound counts messages, not rows.** With batching, the 4,096 bound holds 4,096 times K rows.
- Control rows must be copied before `put` (the feeder thread pickles later).
- Per-step messages are fine in real time on the tiny model but cost 83 percent in as-fast mode. Req 13.3's real-time promise is met for small models only. Req 27.3 should be read the same way.

**OQ affected.** OQ-7, OQ-8.

## 7. Worker-crash evidence (3.6)

**Result.** 49 tests, 5 slow. Worker killed or ended abnormally while the main process keeps its buffer, drains the queues and saves an incident. Tiny model, as-fast stepping, synthetic trigger.

**What worked.**
- SIGKILL mid-run, 18 of 18: exit code -9 and the signal name recorded, no WORKER_EXIT, Partial incident, Replay Available, replay Matched. Exit was seen 3 to 30 ms after the kill.
- Other exits: `os._exit(3)`, unhandled exception, a real MuJoCo fatal error, `sys.exit(0)` and `sys.exit(2)` without WORKER_EXIT, an exception caught by the worker and reported through WORKER_EXIT, and a hung worker (heartbeat timeout 1.0 s, then terminate). All recorded the exit status and gave a Partial, Available incident. The hang was detected in 1.0 s plus 5 to 12 ms.
- Kill during an active capture, all 3 positions (just after trigger, mid-window, just before window end), 6 runs each: Partial 18 of 18, Available 18 of 18, Matched 18 of 18. Post-event steps recorded were exactly what arrived (0 to 461 of 500 in the scaled runs). The saved control rows end at `last_step_received`. Two trigger records: the synthetic detector and a Critical `runtime_error`. Replay Start Checkpoint was step 500 as predicted. With the real 20 s and 10 s defaults (one run per position): checkpoint at step 5000, actual pre-event 20.0 s, post-event 9, 2530 and 4902 of 5000 steps, all Matched.
- Across the suite 81 incidents were replayed in a fresh process: 81 Matched, 0 Different, 2 Unavailable and correctly declined. A negative control (control rows halved) replays as Different. Comparison was at telemetry steps (every 10th step) only. Same environment only.
- Capture_Status Failed (metadata cannot be saved) was tested with an unwritable directory and with a file in place of the directory. Nothing escaped as an exception.

**Negative and surprising results.**
- **Tail loss is not visible as a gap.** In 131 crashed or killed sessions no sequence or step gap appeared. The received data was always a clean prefix. The only in-band evidence is the missing WORKER_EXIT and the exit status. The design sentence "This appears as a tail Gap" cannot be true. `last_step_received` is the evidence boundary and loss after it is unknown to the main process.
- Tail loss on SIGKILL (consumer keeping up, tiny model): K=1 median 13.5 rows (27 ms), range 6 to 38 rows (12 to 76 ms). K=10 median 8 rows, K=50 median 34.5 rows, up to 69 rows (138 ms). An earlier full suite run gave medians 9.5, 10 and 13.5 rows. Read "tens of milliseconds, about 140 ms seen" as an order of magnitude, not a bound.
- Abrupt exits (SIGKILL, `os._exit`) lose the worker's feeder backlog. Exception-style exits flush it and lost 0 rows at K=1 (25 of 25 runs). At K=10 every non-SIGKILL mode lost 0 to 10 rows because the worker did not flush its batcher.
- A checkpoint put just before `os._exit` was lost in 6 of 6 runs. Checkpoints and control travel on different queues, so tails are cut at different points. Those incidents were still Available from step 0.
- **If the consumer is not reading and the worker is blocked on the full control queue, a SIGKILL loses the whole backlog**: 3,777 rows (7.55 s) at K=1, 39,690 rows (79.4 s) at K=10, in 12 of 12 runs. Still a clean prefix, still Partial and Available.
- **A large message can hang the main process.** A message larger than the pipe buffer, cut off when the worker dies, made `Queue.get(timeout=2)` not return within 4 s. Small messages (under 4096 bytes) are written atomically. A checkpoint of a large model (42 KB) is not small. Not tested with a real large checkpoint.
- Spike flaw: for one "crash at step 1" run the reason text says "Replay_Start_Checkpoint missing" although the real cause was a missing control row. Left as is so the results file matches the code.

**Alternative transports (reported, not adopted).** Rows per second with one row per step: `mp.Queue` 13,480, synchronous Pipe 14,620, shared-memory ring 23,840. With a held consumer, `mp.Queue` lost 3,761 rows, the Pipe lost 1 (the worker blocks), and the ring lost 0 but has no backpressure and was lapped in an earlier run (11,104 rows overwritten). These probes carry one stream only.

**Not tested.** Out-of-memory kill, power loss, `kill -STOP`, a full disk, main-process crash, other OS or CPU, other models, real detectors, FastAPI receiver, real-time pacing during a crash, an environment-differs or unavailable replay across machines.

**Consequence for design.** Record `last_step_received` per message type and say that loss after it is unknown. Do not rely on gap detection for tail loss. The worker needs a top-level handler that flushes the batcher and sends WORKER_EXIT with the reason. The receiver must not use a blocking `get()` without a guard.

**OQ affected.** OQ-17 (resolved, the approach holds), OQ-7, OQ-8.

## 8. Decisions and corrections for you

### (a) URDF decision (Req 33.11)

Actuator addition **was demonstrated**, so a fallback is not forced by a technical failure. It was shown only for one fixture and its variants (differential drive, wheel axes along +/-y). Options:

- **U1. Implement Req 33 as designed (recommended).** Offer differential drive only when the compatibility gate passes. Anything else gets Passive only with the reasons shown. State the supported subset plainly in the UI ("two driven wheels about the base y axis") and do not claim arbitrary URDFs.
- **U2. U1 plus fallback F3.** When the gate fails, show the exact MJCF actuator snippet so the developer can add actuators themselves and re-import as MJCF. More work, helps non-standard layouts.
- **U3. F1 only.** URDF is Passive-only. Cheapest, but drops the Req 33 feature that Batch 1B just showed feasible.
- **U4. F2.** Reject URDF and ask for MJCF. Also drops Req 33.

Recommendation: U1. F3 can be added later without redesign.

Related facts you should know: the free base joint and unfused root are edited in memory too, and the derived model needs its mesh files stored with it (section 4).

### (b) Mesh rules (OQ-2)

Proposed rule set (all need your approval):
- **Supported formats:** binary STL (1 to 200,000 faces, MuJoCo's own limit) and OBJ. ASCII STL is rejected; NAVTRACE should give its own clear message rather than MuJoCo's. All other extensions rejected.
- **Preflight checks NAVTRACE must do before compile**, because MuJoCo does none: path confinement (absolute paths, `../`, `meshdir` escapes, symlinks escaping the project and `<include>` outside the project all load in MuJoCo), extension against content (binary STL size equals 84 + 50 times the face count; OBJ is text), and file size and mesh count against the import limits.
- **`package://` options** (MuJoCo does not resolve it at all):
  - P1. Reject always (simplest, safe, recommended for the MVP).
  - P2. Rewrite `package://<name>/<path>` to a managed relative path when `<path>` exists inside the Project_Directory; reject otherwise. Needs a defined rule and a test per case.
  - P3. P2 plus a user-supplied package-root mapping. Most work.
  - Recommendation: P1 first, add P2 if users ask. `file://` and `http://` are always rejected.
- **Silent acceptance.** MuJoCo accepts degenerate triangles and a non-numeric OBJ vertex line without warning. Optional later check; not needed for safety.

### (c) Proposed values (all proposals, all configurable, none applied)

| Item | Proposal | Evidence |
| --- | --- | --- |
| Telemetry rate | 50 Hz | Not the main cost (3.5, 3.4). |
| Checkpoint interval | 1.0 s | Barely changes memory (3.4). Few checkpoints per wall second (3.5). |
| Rolling buffer bound | 100 MB, as a safety limit | Actual use is 0.33 MB (tiny) and 26.3 MB (500-body) at defaults. |
| Queue bounds | telemetry 500 (droppable), checkpoint 64, control 4096, status 64, command 16 | No queue filled with a normal consumer. 4096 control messages is 8.2 s at K=1. Bounds count messages, not rows. |
| Heartbeat timeout | 2 s | 1.0 s worked on the tiny model. 2 s leaves headroom for a long step on a large model. Only the tiny model was measured. If you want a measured value, tell me and I will test it on the 500-body model. |
| Command polling interval | every 10 steps (20 ms of sim time) | Per-step polling halves the tiny model's no-recording speed. Tested only at 1 and 50 steps. Worst added delay at 50 steps is 100 ms, so 10 is a safer pick. |
| Control batching | K=1 in real-time mode. In as-fast mode, K=10 as an option. | K=10 recovers part of the tiny-model overhead. Batching adds up to K-1 unsent rows to tail loss and makes the message bound hold K times more rows. Tail loss did not clearly worsen in the measurements. |
| Default `kv` for URDF actuators | 0.2 with Euler, rejecting `kv * dt / wheel_inertia` of 1 or more | `kv=2` blows up under Euler. |
| Integrator for URDF actuators | Open question, see D5 below | `implicitfast` with `kv=2` was stable in one hand check. |

### (d) Design deviations and corrections found

1. Telemetry drops the **newest** message, not the oldest (design table and diagram say oldest). Cause: `multiprocessing.Queue`.
2. **"Tail Gap" does not exist** in the stream. Correct the design text: `last_step_received` is the boundary, and loss after it is unknown.
3. The queue **bound counts messages, not rows**. With batches the worst-case backlog (and worst-case crash loss when the consumer is stalled) is K times larger: 79 s of simulated time at K=10 against 7.5 s at K=1.
4. **Recording overhead.** One message per step cost the tiny model 83 percent of its as-fast speed (2,797 against 16,700 steps/s), and the 500-body model 24 percent. Real-time pacing is fine for the tiny model (within 0.05 percent). The 500-body model cannot reach real time even without recording (0.93 at best). Implications:
   - OQ-8 and Req 13.3: "within 10 percent of real time" can only be promised for models the machine can sustain. The UI must show the achieved factor. Suggest rewording to say so.
   - Req 27.3: same wording issue.
   - As-fast runs (tests and lifecycle checks) are slowed by recording unless batching is used.
5. **Checkpoint size does not dominate buffer memory.** Controls and telemetry do. The checkpoint interval is therefore a replay-start granularity choice, not a memory choice.
6. **Capture peak RSS.** 189 MB for the large model against 97 MB steady state (1.9 times), about 196 MB with the worker, well under 1.5 GB. The save transient (53.8 MB) can be reduced.
7. **Buffer-limit behaviour** (shortened window, Partial, replay still Available) is my choice and needs your approval (D4).
8. The incident metadata schema needs extra fields for URDF projects (section 4), and the derived model needs stored mesh assets.
9. Detection of a stuck worker depends on heartbeats. A worker busy in one long MuJoCo call will look hung. A paused-but-healthy worker must keep sending heartbeats.
10. A large worker message cut off by a crash can block the receiver. The receiver needs a guard or a transport with end-of-stream.

### (e) What Batch 1B did NOT establish

- Compatibility with any real or third-party URDF, MJCF robot or mesh set. All mesh and URDF fixtures were tiny and generated or hand-written.
- Any drive layout other than two wheels about the base y axis. Any wheel radius or separation check against geometry.
- Long-run or contact-heavy drift between the derived and in-memory model.
- Any other machine, OS, CPU architecture or MuJoCo version. No cross-environment replay was run, so the "Environment differs" and environment-based "Replay unavailable" paths were not exercised here.
- Performance on a quiet machine. All timings are under desktop load.
- Behaviour with FastAPI, uvicorn, WebSocket, browser or 3D viewer traffic, or with real detectors and incident grouping.
- Real models with many contacts, sensors, meshes or large state. Only one synthetic 500-body model without contacts or meshes was used.
- Out-of-memory kills, power loss, full disk, `kill -STOP`, a main-process crash.
- Why the large model slows during a 60 s real-time run.
- The receiver-to-browser latency.
- Telemetry tail loss in detail, and tail loss under real-time pacing.
- Drop-oldest telemetry transport (not built).
- Memory use of mesh models.
- Replay accuracy at every step (comparison was at telemetry steps only).

### (f) Decisions for Checkpoint 4

Each has a recommendation. Nothing proceeds until you decide.

- **D1. URDF workflow (Req 33.11, OQ-1).** Options U1 to U4 in (a). *Recommend U1.*
- **D2. Mesh formats and `package://` (OQ-2).** Binary STL and OBJ only, ASCII STL rejected with a clear message; `package://` option P1, P2 or P3. *Recommend binary STL and OBJ, with P1.*
- **D3. Numeric placeholders (OQ-7, OQ-8).** Accept or change each value in (c): 50 Hz, 1.0 s, 100 MB, the queue bounds, heartbeat 2 s, polling every 10 steps, K=1 real-time with optional K=10 as-fast. *Recommend accepting all as proposed.*
- **D4. Buffer-limit behaviour.** (A) Shortened window: Partial, replay Available from the later checkpoint, labelled partial replay. (B) Shortened window: Partial and replay Unavailable. *Recommend A, because the control history from the later checkpoint is gap-free.*
- **D5. URDF actuator `kv` and integrator.** (A) Keep Euler, default `kv=0.2`, reject unstable values. (B) Switch URDF-derived models to `implicitfast` and allow larger `kv`. B changes the model's physics and was verified only once by hand. *Recommend A for the MVP; revisit B if the 10 to 15 percent motion shortfall is a problem.*
- **D6. Telemetry transport.** (A) Accept drop-newest with `multiprocessing.Queue`. (B) Build a drop-oldest transport (shared ring or producer-side pending buffer). *Recommend A. The design text is corrected; replay is unaffected because telemetry gaps do not affect replay.*
- **D7. Control transport and tail loss.** (A) Keep `mp.Queue` and accept tens of milliseconds of tail loss, with `last_step_received` as the boundary. (B) Synchronous Pipe: about 1 row lost, but the worker blocks when the consumer is slow. (C) Shared-memory ring: fastest, no backpressure. *Recommend A. Replay is still Matched from the last received step in every measured case. Choose B only if losing the last tens of milliseconds before a crash is not acceptable.*
- **D8. Design wording corrections.** Replace "tail Gap" with the `last_step_received` boundary, change "drop oldest" to the actual behaviour under D6, restate the queue bound in messages, and reword Req 13.3 and 27.3 so the real-time promise applies only when the machine can sustain it. *Recommend approve.*
- **D9. Heartbeat timeout measurement.** Accept 2 s as a proposal, or ask for a measurement on the 500-body model first. *Recommend accept, and verify it when the real worker is built.*
- **D10. OQ-24 (tenth status "Timed Out") and other open items** are unaffected by Batch 1B and remain open.

## 9. Test results (task 3.7 run)

Run alone, one after the other, with no other test process of mine running. The IDE and browser were open. Load average was 3.0 before the first run and 4.1 after the second.

- `.venv/bin/python -m pytest -q`: **327 passed**, 0 failed, 0 skipped, 206 s.
- `.venv/bin/python -m pytest -q -m slow`: **11 passed**, 316 deselected, 0 failed, 88 s.

No failures, so no shared-`.tmp` collision from the earlier concurrent 3.1 and 3.2 runs showed up. The slow tests are included in the 327.

Nothing was installed. No spike code, tests or other spec files were changed by this task. The only file added is this one.
