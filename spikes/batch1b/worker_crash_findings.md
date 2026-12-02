# Batch 1B 3.6: worker-crash evidence preservation

Environment: MuJoCo 3.17.0, numpy 2.5.5, Python 3.12.3, Linux x86_64, 4 logical CPUs, i5-7300U laptop, 8.2 GB RAM, tiny diff-drive model, dt 0.002.
Code: `spikes/batch1b/worker_crash.py`. Tests: `tests/spikes/batch1b/test_worker_crash.py` (49 tests; 5 are marked `slow`). Raw numbers: `spikes/batch1b/worker_crash_results.json` (one suite run, ~11 minutes). Full suite after this task: `pytest -q` gives 327 passed in 129 s (278 before this task + 49).

**These numbers are for this one laptop, one model, one OS. No claim is made about other machines.** Tail-loss figures vary a lot between repeats and between whole suite runs (see "Spread").

## Validity of the timings (not run "alone" in the strict sense)

I could not close the IDE and browser: Kiro, Chrome and the desktop shell ran throughout (about 1.3 cores, as in task 3.5). The suite itself keeps two processes busy (worker and main). The 1-minute load average on 4 CPUs was 3.70 at the start of the suite, 6.74 after the steady-state section, 5.39 after the abnormal-exit section, 5.04 after the capture section and 4.88 at the end. Nothing else of mine ran concurrently. Treat the tail-loss numbers as "under moderate background load".

## What was built

- Worker (`spawn`): steps the tiny model and sends the design's enveloped tuples `(type, run_id, seq, step, payload)` over bounded `multiprocessing.Queue`s with the design bounds (telemetry 500 droppable, checkpoint 64 and control 4096 never dropped, status 64). One CONTROL_INPUT per step (K=1) or batches of K rows (K=10, 50) using the batcher from `pacing.py` (imported, not edited). It sends a heartbeat RUN_STATUS every 0.25 s of wall time and WORKER_EXIT on a normal end. Control row k is applied at state k; checkpoint at step 0 and every 500 steps; telemetry (the 12 Batch 1A measurement columns) every 10 steps.
- Truth side channel (measurement only): a shared `multiprocessing.Array` that the worker updates every step (last control row computed, last row handed to a `put()` that returned, last state reached, "blocked on full queue" flag). The main process reads it only to time external kills and to compute tail loss after the fact. It is never used as evidence.
- Main-process `Recorder`: checks run_id (stale messages discarded and not counted as heartbeats), per-type Sequence_Number continuity, CONTROL_INPUT Step_Index continuity per row (also inside batches), duplicates and out-of-order arrivals (flagged and discarded), maps checkpoint and telemetry seq gaps to step ranges, keeps a rolling buffer with the Requirement 32.7 retention rule, runs a synthetic trigger at a chosen control step, keeps recording through the post-event window, and saves an incident on worker exit.
- Supervisor loop: detects exit (exit code, negative = signal), missing WORKER_EXIT, a heartbeat timeout (1.0 s used here, a proposal only) which ends in `terminate()`, then drains the queues until two consecutive empty passes.
- Incident: `incident.json` + `recording.npz` + a copy of the model, with Capture_Status (Complete / Partial / Failed), Replay_Availability with named reasons, trigger records, actual pre- and post-event durations, worker exit status, last step per message type, gaps, SHA-256 hashes of the recording and the model. Metadata is written last (atomic rename).
- Replay: `replay_incident` verifies hashes, then a fresh `spawn` process compiles the stored model, restores the checkpoint with `mj_setState(mjSTATE_INTEGRATION)`, applies the recorded ctrl rows in order up to the last received row, and returns measurements. The main process compares them with the telemetry it recorded, using the Batch 1A tolerance table and `signal_metrics` (position 1e-6 m, angle 1e-6 rad with wrapped yaw, velocity 1e-5, time 1e-9 s). Comparison happens at the telemetry steps only (every 10 steps), not at every step.
- Transport probe (`transport_probe`): a tiny stepping loop that sends one row per step over `mp.Queue`, a synchronous `multiprocessing.Pipe`, or a `shared_memory` ring with a published counter, plus a `none` baseline. Reported only, not adopted.

## (1) SIGKILL mid-run, steady state

External `os.kill(pid, SIGKILL)` from the main process when the worker's true progress passes a random step in 3000..8000. 6 repeats per framing. Tail loss = last control row the worker computed minus the last control row the main process received after draining to end of stream.

| Framing | tail rows (min / median / max) | tail sim time (min / median / max) | of which unsent in the worker's batcher (median / max) | of which handed to `put()` but never received (median / max) |
| --- | --- | --- | --- | --- |
| K=1 | 6 / 13.5 / 38 | 12 / 27 / 76 ms | 0 / 1 | 13 / 38 |
| K=10 | 0 / 8 / 14 | 0 / 16 / 28 ms | 6 / 10 | 0 / 10 |
| K=50 | 9 / 34.5 / 69 | 18 / 69 / 138 ms | 16 / 39 | 0 / 50 |

- Exit code -9, signal SIGKILL, no WORKER_EXIT, detected by process exit in all 18 runs. Time from sending SIGKILL to the supervisor seeing the exit (K=1 / K=10 / K=50, min / median / max): 5.3 / 10.5 / 30.3 ms, 4.7 / 7.1 / 11.1 ms, 3.4 / 6.6 / 12.0 ms.
- The main process kept its buffer in all 18 runs, drained, and saved an incident: Capture_Status Partial, Replay_Availability Available, replay Matched 18/18.
- **No sequence gap and no step gap appeared in any of the 131 crashed or killed sessions in this suite.** The received data is always a clean prefix of each stream. Tail loss is invisible in-band: nothing in the stream says rows are missing. The only in-band signals are the missing WORKER_EXIT and the exit status. The design text "This appears as a tail Gap" (Worker exit and failure handling) does not hold for what the main process can observe; the true loss is known only from the side channel used here. Consequence: the incident's `last_step_received` is the honest boundary, and the design should say that loss after that step is unknown.
- Mechanism (evidence: the blocked-queue experiment in (5), and the graceful-exit rows in (2)): `mp.Queue.put()` returns once the message is in the producer's feeder-thread buffer. Whatever is still in that buffer when the process dies is lost. Data already written to the OS pipe stays readable.
- Spread: an earlier complete suite run (same code except the transport probe, not stored in the JSON) gave K=1 median 9.5 (0 to 16), K=10 median 10 (1 to 19), K=50 median 13.5 (10 to 40) rows. The run stored in the JSON gave the numbers above. The two runs differ by up to 2.5x in the median, with load average and desktop activity differing. Take "tens of milliseconds, up to about 140 ms seen" as the order of magnitude when the consumer keeps up, not a bound.
- Batching K=10 and K=50 did not make the median tail loss clearly worse in these runs. Its bound is different: up to K-1 (49) rows can sit in the batcher in addition to the feeder backlog, and the worst K=50 run lost 69 rows (138 ms).

## (2) Abnormal exits

Crash injected by the worker at the top of a random step in 3000..6000 (K=1: 5 repeats per mode, K=10: 3 repeats). Every mode: no WORKER_EXIT received, incident saved Partial and Available, zero sequence or step gaps, and the first replayed incident of each mode (16 of them) replayed Matched.

| Mode | exit code / signal seen | detected by | tail rows K=1 (per run) | tail rows K=10 (per run) |
| --- | --- | --- | --- | --- |
| SIGKILL by the worker itself | -9, SIGKILL | process exit | 0, 0, 40, 19, 0 | 2, 8, 7 |
| `os._exit(3)` | 3 | process exit | 0, 8, 0, 3, 0 | 10, 7, 10 |
| unhandled Python exception | 1 | process exit | 0, 0, 0, 0, 0 | 3, 7, 0 |
| MuJoCo error (`mujoco.FatalError` from `mj_applyFT` with an invalid body, a genuine `mju_error`) | 1 | process exit | 0, 0, 0, 0, 0 | 7, 2, 3 |
| `sys.exit(2)` | 2 | process exit | 0, 0, 0, 0, 0 | 9, 3, 4 |
| `sys.exit(0)` without WORKER_EXIT | 0 | process exit, exit message missing | 0, 0, 0, 0, 0 | 4, 0, 7 |
| exception caught by the worker, which sends WORKER_EXIT "exception: ..." then returns | 0 | exit message with an exception reason | 0, 0, 0, 0, 0 | 0, 7, 3 |
| hang (alive, silent) | -15 (SIGTERM from the supervisor) | heartbeat timeout (1.0 s) | 0, 0, 0, 0, 0 | 5, 2, 2 |

- The only modes that skip the feeder-thread flush are the ones that end the process abruptly (SIGKILL, `os._exit`). An unhandled exception, a MuJoCo error and `sys.exit` unwind through `multiprocessing`'s exit path, which joins the queue feeder threads. For K=1 that gave 0 lost rows in 20 of 20 runs (exception, MuJoCo error, `sys.exit(2)`, `sys.exit(0)`) and in the 5 caught-exception runs. The pipe must keep being read during that exit; the supervisor loop does. A worker whose exit hangs while the consumer is not reading would hang at exit (not tested).
- With K=10 every non-SIGKILL mode still loses rows, because my worker does not flush the batcher before it exits (rows 0 to 10). A worker top-level handler that flushes the batcher would cut that loss for the exception-style exits; not tried.
- Hang: the supervisor saw 1.0 s of silence, called `terminate()`, and the process was gone 5 to 12 ms later (8 measurements). For K=1 the hung worker's feeder had already flushed everything (0 rows lost). Detection of a hang takes the configured silence (1.0 s here); a paused-but-healthy worker would need to keep sending heartbeats (this spike has no pause).
- Heartbeats sent while the worker is blocked on a full queue keep the supervisor quiet, so a worker that is only blocked is not terminated.
- Not covered: an exception inside the heartbeat path, and a worker stuck inside one long MuJoCo C call. The first would be an exception; the second is the same silent-worker case as the hang, but SIGTERM handling inside a long C call was not tested.

## (3) Worker terminated during an active capture

Synthetic trigger at control step T=1750 (3.5 s). Scaled windows: pre 2 s (1000 steps), post 1 s (500 steps). The expected Replay_Start_Checkpoint is the latest checkpoint at or before T minus 1000 steps = step 500. 6 external SIGKILLs per case, fired when the main process had (a) just processed the trigger, (b) received control row T+250, (c) received control row T+450. Post-event steps actually recorded per run:

| Case | post-event steps recorded (6 runs) | window | Capture_Status | Replay_Availability | replay |
| --- | --- | --- | --- | --- | --- |
| (a) right after the trigger | 10, 0, 29, 0, 2, 0 of 500 | incomplete in 6/6 | Partial 6/6 | Available 6/6 | Matched 6/6 |
| (b) mid post-window | 250, 343, 250, 267, 255, 253 of 500 | incomplete in 6/6 | Partial 6/6 | Available 6/6 | Matched 6/6 |
| (c) just before the window ends | 450, 461, 454, 456, 456, 450 of 500 | incomplete in 6/6 | Partial 6/6 | Available 6/6 | Matched 6/6 |

The kill is delivered a few milliseconds after the main process sees the row, so the recorded count overshoots the threshold by up to 93 steps in one run (b: 343, a backlog that the receiver processed in one pass). I also ran one deterministic case per position (the worker kills itself at T+5, T+250, T+490 after sleeping 0.3 s so its feeder flushes): last received step 1754, 1999, 2239, post-event 0.008 s, 0.498 s, 0.978 s, all Partial, Available and Matched, zero tail loss.

What each saved incident contained (checked in tests and in the stored runs):

- `replay_start_checkpoint` at step 500 (sim 1.0 s), actual pre-event duration 2.5 s against the nominal 2.0 s (it can exceed the nominal by less than one checkpoint interval, as in the design). A trigger earlier than the pre-event window uses the step 0 checkpoint (tested with T=700: start 0, pre-event 1.4 s).
- Capture_Status Partial, `post_event_complete` false, `post_event_steps_recorded` and `actual_post_event_s` equal to what arrived, `missing_items` naming "post_event_evidence: N of 500 steps recorded". The saved control rows end exactly at `last_step_received`. No post-event rows were created (tested: the saved ctrl range ends at the last received row).
- Two trigger records in order: the synthetic detector (step T) and a `runtime_error` record at Critical severity at the last received step.
- Worker exit status: exit code, signal number and name, `exit_message_received` false, `last_step_received`, last step per message type (control, telemetry, checkpoint, status), `detected_by`.
- No gap named in any of these runs because none occurred. Gap naming is covered by synthetic tests (control step gap, checkpoint gap, telemetry gap that does not make replay unavailable).
- Replay_Availability Available only when a Replay_Start_Checkpoint exists, the control history from it to the last received step is gap-free, and no control or checkpoint gap lies inside the retained window. Hashes of the recording and model are verified at replay time (a tampered recording is declined with "recording.npz hash mismatch"; tested). When one of those fails the status is Unavailable and the reasons are listed (tested with a missing control row, a missing checkpoint gap, a missing start checkpoint, no control rows).
- Capture_Status Failed when the metadata cannot be saved: tested with a read-only directory and with a file in place of the directory. No exception escapes, `save_error` and a notification are recorded, Replay_Availability Unavailable.
- The run-ended-before-the-window-closed case (Requirement 17.8, a normal WORKER_EXIT while capturing) saves Partial without a runtime-error trigger record (tested). A window that completes normally saves Complete and stops recording rows at the window end (tested with a real worker).

### With the real 20 s / 10 s defaults

Trigger at control step 15000 (30 s), worker ran about 17,500 to 20,000 steps. One run per case (external SIGKILL):

| Case | Replay_Start_Checkpoint | actual pre-event | post-event recorded | tail rows | checkpoints retained | replay |
| --- | --- | --- | --- | --- | --- | --- |
| (a) after the trigger | step 5000 (10 s) | 20.0 s | 9 of 5000 steps (0.018 s) | 0 | 21 | Matched, 1001 telemetry rows compared |
| (b) mid post-window | step 5000 | 20.0 s | 2530 of 5000 (5.06 s) | 0 | 26 | Matched, 1254 rows compared |
| (c) just before the end | step 5000 | 20.0 s | 4902 of 5000 (9.80 s) | 0 | 30 | Matched, 1486 rows compared |

All three: Partial, Available, no gaps, ctrl rows 10,010 / 12,531 / 14,903 saved. A slow-marked test with a deterministic kill at T+2500 asserts start checkpoint 5000, pre-event 20.0 s, 2499 post-event steps, nothing retained before step 5000, and replay Matched.

## (4) Is the incident usable?

Yes, for every incident that was Available. Across the suite, 81 incidents were replayed in a fresh process from the saved checkpoint with the recorded ctrl rows and compared with the main-process telemetry: 81 Matched, 0 Different. 2 incidents were Unavailable and were correctly declined (no start checkpoint; checkpoint but no control row). Replay used the same machine, MuJoCo version and CPU architecture, so Matched is the only possible positive outcome here.

Negative control (test): re-sealing an incident (new hash) with its ctrl rows halved replays as Different, so the comparison is not vacuous. The comparison covers telemetry at 50 Hz only, not every step.

## (5) Edge cases

| Case | Result |
| --- | --- |
| Crash before the first checkpoint arrives (`os._exit` at step 0) | Partial, Unavailable: "Replay_Start_Checkpoint missing" and "no control rows"; replay declines with the reasons. |
| Crash at step 1, right after control row 0 was put (6 runs) | In 5 runs checkpoint 0 and row 0 arrived: Partial, Available (a replay of one row), replay Matched. In 1 run the checkpoint and telemetry arrived but row 0 did not: Unavailable. The stored reason text for that run says "Replay_Start_Checkpoint missing" although checkpoint 0 was received; the real cause is the missing control row. That wording is a flaw of this spike, not fixed so the results file matches the code. |
| Crash right after a checkpoint was put (`os._exit` at step 500, 6 runs) | The step-500 checkpoint was **lost in 6 of 6 runs** (it was in the feeder buffer); control rows arrived to 499 in 5 runs and to 483 in one (16 rows lost). All 6 incidents Available and Matched (they start from checkpoint 0). Checkpoints and control travel on different queues with different feeder threads, so a type-by-type tail cut is skewed. |
| Crash while the queue holds unread messages (consumer not reading), worker blocked on a full control queue, then SIGKILL | Worker stalled at the 4096-message bound; **3,777 rows (7.55 s of sim time) lost in 6 of 6 K=1 runs**. With K=10 the same bound holds 4096 messages = **39,690 rows (79.4 s of sim time) lost in 6 of 6 runs**, because the bound counts messages, not rows. The pipe itself held about 320 messages at K=1 (about 128 at K=10), the 64 KB pipe buffer, and that part was read after death. The received data was still a clean prefix: no gap, Partial, Available, replay Matched in all 12. |
| Duplicated message | Flagged as `duplicate`, discarded (synthetic test). |
| Late message that fills an earlier gap | Flagged as `out_of_order`, discarded, the gap stays recorded (synthetic test). This is the spike's policy; `mp.Queue` cannot deliver such messages. |
| Stale run_id | Discarded, not counted as a heartbeat or as accepted traffic, `seq` state untouched (synthetic test; and 3 injected stale messages through real queues were all discarded while the 1481 current messages were accepted). |
| Message larger than the pipe buffer when the worker dies mid-write | A plain `Queue.get(timeout=2)` in the main process **did not return within 4 s** (it read the header, then waited for the rest of the message; the main process holds a write end, so there is no EOF). Tested with an 8 MB message in a subprocess with a hard timeout. Messages under 4096 bytes (all messages in this spike, including checkpoints of the tiny model at 669 bytes) are written atomically. A checkpoint of a large model (42 KB in task 3.5) is not. The synchronous-Pipe probe closes the main's write end and then gets `EOFError` at the end; I did not test a half-written large message on that transport. |

## Alternative transports (reported, not adopted)

Tiny model, one row per step, `mj_step` real, consumer in the main process. 3 repeats of 30,000 steps (no kill) and 6 SIGKILL runs at a random 0.5 to 1.5 s per transport; "held consumer" = the consumer does not read for the first 2.0 s and the worker is killed at 1.5 s (3 runs).

| Transport | steps/s, no kill (min / median / max) | tail rows after SIGKILL, consumer keeping up | tail rows after SIGKILL, consumer held | end-of-stream signal |
| --- | --- | --- | --- | --- |
| none (loop only, no transport) | 39,950 / 41,620 / 44,920 | n/a | n/a | n/a |
| `mp.Queue` bound 4096 | 12,670 / 13,480 / 14,410 | 0 / 1 / 1 | 3,761, 3,761, 3,761 | none (poll finds the queue empty) |
| synchronous `Pipe` (main closes its write end) | 10,900 / 14,620 / 15,820 | 1 / 1 / 1 | 1, 1, 1 (the worker blocks in `send`, so it also stalls like a bounded queue) | `EOFError` |
| `shared_memory` ring, 65,536 rows, no backpressure | 22,960 / 23,840 / 25,850 | 0 / 0 / 1 | 0, 0, 0 in this run | none; reader compares a published counter |

- On this loop the sync Pipe costs about the same as `mp.Queue` (the ranges overlap). With a consumer that keeps up, `mp.Queue` also lost only 0 or 1 row in this probe, so the two do not differ there (the probe has no heartbeat, telemetry or checkpoint traffic, and its tail was smaller than in the full sessions of (1)). They differ when the consumer is held: the pipe never lost more than the one row being written when the process died, because backpressure stops the worker, while the bounded queue lost its whole feeder backlog (3,761 rows).
- The shared-memory ring is about 1.8x faster than `mp.Queue` in this loop and lost 0 or 1 row. It has no backpressure: in the earlier full run, a held consumer with the worker running about 40,000 steps/s lapped the 65,536-row ring and 11,104 rows were overwritten and counted as such; in the stored run (about 24,000 steps/s) it did not lap.
- Not measured: the cost on the main-process side, multiple message types over one pipe, telemetry drop-oldest, partial-message behaviour of the pipe, behaviour on a full pipe with several types. The sync-Pipe and shared-memory probes carry one stream only. Nothing here is a recommendation; adoption would change the design's per-type bounded queues.

## Proposals (not applied, for the user's decision)

All pending approval, all configurable.

- Record `last_step_received` per message type as the evidence boundary and say in the design that loss after it is unknown to the main process (the "tail Gap" wording in the design cannot be detected in-band).
- Heartbeat timeout: 1.0 s worked here (hang detected in 1.0 s plus up to 12 ms to terminate). A higher value (for example 2 to 5 s) would be safer against long single steps of large models; not measured here because I tested only the tiny model.
- Keep the queue bounds as proposed in 3.5 if the main process always keeps reading. If a stalled consumer is a realistic case, the 4096-message control bound is also the worst-case tail loss (7.5 s at K=1, 79 s at K=10 at dt 0.002), and with K>1 the bound should be stated in rows or reduced. A smaller control bound reduces the loss but increases stall frequency (the measured trade-off in 3.5).
- If tail loss of tens of milliseconds is acceptable (as here), `mp.Queue` is enough and the evidence is still replayable up to `last_step_received`. If it is not, a synchronous Pipe (about 1 row lost) is the smaller change than shared memory; the cost is that the worker blocks when the consumer is slow, for telemetry too, unless messages of different types use separate pipes.
- A worker top-level handler that sends WORKER_EXIT with the exception reason, flushes its batcher and then exits normally makes exception-style exits lose almost nothing and gives a stated reason. It does not help SIGKILL, `os._exit` or a hang.
- For large messages (checkpoints of big models) the receiver must not use a blocking `get()` without a guard, or must use a transport that gives EOF.
- Only the `Recorder` logic would carry over into `navtrace/`; the dict-based buffer here is a stand-in for the numpy rings of task 3.4.

## What was not tested

- Out-of-memory kill, power loss, kernel panic, `kill -STOP`, a full disk while saving, a disk error during `np.savez` (only a missing or unwritable directory), a crash of the main process, another OS or CPU architecture. SIGKILL and the listed exits were the only terminations tried.
- Models other than the tiny one, large checkpoints, contact-heavy runs, real detectors (the trigger is synthetic), the real receiver thread inside FastAPI, the browser side, and the overlap of two incidents.
- Telemetry tail loss was recorded (last telemetry step per type) but not analysed in detail. Telemetry and checkpoint tails are cut at different points from the control tail; I did not check how often a needed checkpoint is the one lost, except in the "right after a checkpoint" case.
- Replay comparison covers telemetry at every 10th step; control and state were not compared at every step.
- Only a Same_Environment replay was run, so the Environment differs and Replay unavailable (environment) outcomes were not exercised here beyond the unit logic of Batch 1A.
- Real-time pacing was not used (as-fast stepping), so tail loss at real-time pacing was not measured. The feeder backlog in rows at that slower rate is unknown.
- Whether `exit_message_received` should be false when a worker sends an exception reason through WORKER_EXIT is a design question; this spike records it as true with the reason and still treats the exit as a Critical runtime error.
- No part of this was run on a quiet machine; the tail-loss medians moved up to 2.5x between two complete runs.
