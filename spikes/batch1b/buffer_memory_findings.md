# Batch 1B 3.4: rolling-buffer memory

Environment: MuJoCo 3.17.0, numpy 2.5.5, Python 3.12.3, Linux x86_64, 4 CPUs, 8.2 GB RAM (Reference_Machine class laptop).
Code: `spikes/batch1b/buffer_memory.py`. Tests: `tests/spikes/batch1b/test_buffer_memory.py` (25 tests; full suite 261 passed). Raw numbers: `spikes/batch1b/buffer_memory_results.json`. Incident files from the runs are in `.tmp/buffer_memory/` (about 38 MB each for the large model).

Units: 1 MB = 10^6 bytes everywhere. RSS is read from `/proc/self/status` (`VmRSS`, and `VmHWM` after resetting it through `/proc/self/clear_refs`; the reset worked). Every repeat ran in a fresh child process, 3 repeats per model, one after the other.

## What was measured

A Main_Process-side buffer with preallocated numpy float64 rings: one control row per physics step (timestep 0.002 s, 500 rows/s), telemetry at 50 Hz, and an `mjSTATE_INTEGRATION` checkpoint at step 0 and every 1.0 s. Defaults are Pre_Event_Window 20 s, Post_Event_Window 10 s. All of these defaults except the pre and post windows are proposals still pending user approval (OQ-7).

Telemetry row (float64): `sim_step, sim_time, base_x, base_y, base_yaw, lin_vel x3, ang_vel x3`, then every non-base joint qpos and qvel, then `n_contacts, peak_contact_normal_force, peak_penetration` (contacts capped at the first 16 per sample). Tiny model: 18 columns. Large model: 1010 columns.

Models:

| | tiny_diffdrive.xml | synthetic "large" |
| --- | --- | --- |
| nbody / njnt / ngeom | 4 / 3 / 6 | 500 / 499 / 2000 |
| nq / nv / na / nu | 9 / 8 / 0 / 2 | 505 / 504 / 0 / 200 |
| `mj_stateSize(mjSTATE_INTEGRATION)` | 60 floats = 480 B | 5218 floats = 41,744 B |
| control bytes per step | 16 B | 1,600 B |
| telemetry bytes per row | 144 B | 8,080 B |

The large model is MJCF text generated with the standard library (`large_mjcf()`): a free-floating base plus 83 hinge chains of up to 6 links, 4 geoms per body, motors on the first 200 hinges. It compiles and steps finitely (checked over 5 s and by a test), at about 1.2 times real time on this machine (45 s of recording took 49 s). Sizes used: `nbody` is 500 counting the world body, 499 joints (one free joint plus 498 hinges) instead of 500, 2000 geoms, 200 actuators. That is the OQ-13 proposal limit, not above it. This is one synthetic model with no mesh geoms and almost no contacts (80 contacts at 5 s, mostly the floor); it does not represent every model near the limit.

**The checkpoint does not dominate.** The expectation was that the 41.7 KB checkpoint would be the largest item for the large model. It is not: at 21 retained checkpoints it is 1.0 MB, against 16.8 MB of controls and 8.5 MB of telemetry. The control vector (200 actuators at 500 Hz) is the largest term, then telemetry (all 1000 joint coordinates at 50 Hz). A model where checkpoint size dominates would need a very large state with few actuators. That case was not measured.

## Buffer contents at steady state (after 45 s of simulated time, buffer wrapped)

| | tiny | large |
| --- | --- | --- |
| retained control rows | 10,500 | 10,500 |
| retained telemetry rows | 1,050 | 1,050 |
| retained checkpoints | 21 | 21 |
| retained pre-event span | 20.998 s | 20.998 s |
| ctrl ring | 168,016 B | 16,801,600 B |
| telemetry ring | 151,488 B | 8,500,160 B |
| checkpoint ring | 11,520 B | 1,001,856 B |
| **numpy allocated (total buffer)** | **0.33 MB** | **26.30 MB** |
| numpy used by retained data | 0.33 MB | 26.16 MB |
| vs 100 MB proposal | 0.3 percent | 26 percent |

Retained span is the 20 s window plus up to one checkpoint interval (here 20.998 s), as the retention rule predicts.

## RSS by stage (MB; min / median / max over 3 runs)

| Stage | tiny | large |
| --- | --- | --- |
| (a) idle, numpy + mujoco + spike imports | 52.2 / 52.2 / 52.2 | 52.1 / 52.2 / 52.2 |
| (b) model loaded | 55.5 / 55.5 / 55.5 | 66.7 / 66.8 / 66.9 |
| (c) stepping 10 s, no recording | 56.4 / 56.4 / 56.4 | 70.7 / 70.8 / 70.8 |
| (d) recording, steady state (45 s) | 56.9 / 56.9 / 56.9 | 97.3 / 97.4 / 97.4 |
| (e1) after freeze of pre-event copy | 57.3 / 57.3 / 57.3 | 122.7 / 122.8 / 122.9 |
| (e2) after 10 s post-event recording | 57.3 / 57.3 / 57.3 | 135.0 / 135.2 / 135.2 |
| (e3) after Incident written to disk | 58.0 / 58.0 / 58.0 | 147.6 / 147.7 / 147.7 |
| **(e) peak during capture (VmHWM)** | **58.0 / 58.0 / 58.0** | **188.9 / 189.0 / 189.0** |
| (f) after capture released | 58.0 / 58.0 / 58.0 | 109.0 / 109.1 / 109.2 |

The run-to-run spread is 0.1 MB for the stages and 0.1 MB for the peak, so the numbers are stable on this machine. The machine was not idle: the IDE and a browser were running. Before each measurement MemAvailable was 2.27 to 2.56 GB and the 1-minute load average was 2.1 (first runs) to 3.9, with 4 CPUs (stored per run in the results file). I could not stop the IDE, so memory numbers carry no timing claim. Timing was not measured here (task 3.5).

Capture detail (large model, same in all 3 runs):

| Item | Bytes |
| --- | --- |
| frozen pre-event copy | 26,160,624 |
| post-event arrays (preallocated for 10 s) | 12,507,264 |
| Incident `recording.npz` on disk | 38,627,336 (tiny: 495,352) |
| rows in the file | 15,500 ctrl, 1,550 telemetry, 31 checkpoints |
| RSS rise during `save_incident` | 53.8 MB (tiny: 0.73 MB) |

(The frozen copy holds the 21 retained checkpoints, 10,500 ctrl rows and 1,050 telemetry rows at the trigger.)

Observations:

- Capture roughly doubles the buffer: RSS at (d) 97.4 MB, at the capture peak 189.0 MB, so +91.6 MB over steady state for a 26.3 MB buffer. The parts are: frozen copy 26.2 MB, post-event arrays 12.5 MB, and a 53.8 MB transient during the save.
- The save transient is larger than a pure streaming write would need. `save_incident` builds contiguous `ctrl` (24.8 MB) and `telemetry` (12.5 MB) arrays by concatenating the pre and post parts, 37.3 MB in total, and `np.savez` also writes through a buffer. The 53.8 MB rise is consistent with these two sources. I did not isolate each source, so treat that split as an inference. Saving the pre and post parts as separate arrays would avoid the 37.3 MB of concatenation copies; that was not implemented or measured.
- After release (f), RSS is 109.1 MB, 11.7 MB above (d). I did not investigate why; this looks like freed memory the allocator did not return to the OS. It did not grow across the 3 runs.
- The frozen copy plus post-event arrays are held outside the 100 MB bound (see below).

## Memory bound behaviour (chosen, tested)

The retention rule alone, on both models, is far below 100 MB at the defaults: 0.33 MB and 26.3 MB. To see the bound act, the tests shrink it (synthetic buffer at half its nominal size) and `plan_capacity` shows the large model:

| Bound | Retained span capacity (large, interval 1.0 s) |
| --- | --- |
| 100 MB | 21.0 s (nominal, not limited) |
| 30 MB | 21.0 s (not limited) |
| 26 MB | 20.78 s (limited) |
| 20 MB | 15.98 s (limited) |
| 10 MB | 7.95 s (limited) |

Behaviour (documented in the module docstring):

1. The rings are sized once. When the nominal span does not fit under the bound, the span is capped.
2. The retained start moves forward to the next checkpoint. Control rows, telemetry and checkpoints earlier than that checkpoint are dropped together, so the buffer is always one checkpoint plus every control row after it. Nothing is dropped inside the retained window, and reading a row before the start raises an error instead of returning stale data. Tests check that all rows, telemetry samples and checkpoints in the shortened window are present with the right values.
3. The window is flagged shortened. A capture taken from it records the actual pre-event duration, sets Capture_Status Partial with the missing item named ("pre-event window shortened by memory bound: X s of nominal 20 s"), and keeps Replay_Availability Available from the later Replay_Start_Checkpoint, labelled as a partial replay (Requirement 21.13). Replay is not made Unavailable because the control history from that checkpoint is gap-free. **This is my choice; it needs the user's approval.** The alternative is to mark replay Unavailable.
4. If even one checkpoint interval of history does not fit, that minimum is still kept and `bound_exceeded` is set. Dropping it would leave no replayable evidence. The bound is then not honoured.
5. The bound covers the rolling buffer only. The frozen copy and post-event arrays during capture add to it (about 38.7 MB for the large model at defaults, plus the 53.8 MB save transient).

The buffer stays bounded over a long run: a test feeds 30 s then 120 s of simulated steps and checks allocated bytes are constant, span never exceeds P + interval + 1 rows, and RSS growth is under 15 MB (allocator noise). The retention rule test checks, at 11 step indices including exact boundaries, that the start is the latest checkpoint at or before `k - P` (step 0 when the run is younger than the window).

## Compared with the proposals

- 100 MB buffer bound (OQ-7): both models are well under it at 20 s, 1.0 s, 50 Hz (0.33 MB and 26.3 MB). The large model reaches 100 MB at about 79 s of pre-event window, or about 77 s with a 0.5 s interval, 80 s at 2 s, 77 s at 5 s, 73 s at 10 s. Checkpoint interval barely changes this, because controls and telemetry dominate. Raising telemetry to 100 Hz for the large model increases the buffer from 26.3 to 34.8 MB.
- 1.5 GB combined resident memory (Requirement 27.4): the Main_Process-side numbers are 97 MB steady and 189 MB peak during capture for the large model, on top of the worker's own memory, which this task did not measure (task 3.5). The whole NAVTRACE (FastAPI, uvicorn, browser server code) was not included, so this is not a total.

## Recommendations (for the user's decision, not applied)

- Keep the 100 MB bound as a safety limit, not as the working size. At the OQ-13 proposal limit and the defaults the buffer uses 26 percent of it.
- Keep the 1.0 s checkpoint interval and 50 Hz telemetry. Neither is the main cost.
- Plan for the Main_Process peak during a capture of the large model to be about 1.9 times its steady-state RSS (189 MB against 97 MB), which is 91.6 MB above the steady state for a 26.3 MB buffer. Reduce the save transient by writing the pre and post parts as separate arrays, or by streaming into the zip; this is an implementation choice for task 9 or later, not decided here.
- If the bound is hit in practice, the cheapest reductions are a shorter Pre_Event_Window and storing telemetry joint columns as float32. Neither was tried.

## Limits of this evidence

- One synthetic large model and one tiny fixture. The large model has almost no contacts, no sensors and no mesh geoms, so its checkpoint (41.7 KB) and telemetry sizes reflect this layout only. Models with sensors, many contacts, plugin state or large `na`/history would change state size; sensors would affect telemetry only if added to it.
- The telemetry column set is my reading of the design ("base pose, velocities, joint positions and velocities, selected contact measurements"). The "selected" contact columns are 3 summary values.
- RSS figures are for this machine, this allocator and Python 3.12.3, with an IDE and browser running. They are not claims about other machines.
- Telemetry and recording are driven in-process here. The worker, queues, the message receiver and Python object overhead of real messages are not in these numbers; the real Main_Process receives messages and will hold additional per-message objects before copying them into the rings (task 3.5).
- The post-event arrays are preallocated at their full size, so RSS only rises when the pages are first written (e1 to e2).
