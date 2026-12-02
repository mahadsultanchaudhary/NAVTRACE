# Batch 1B 3.5: recording overhead and real-time pacing

Environment: MuJoCo 3.17.0, numpy 2.5.5, Python 3.12.3, Linux x86_64 (kernel 7.0.0-44), 4 logical CPUs, i5-7300U laptop, 8.2 GB RAM.
Code: `spikes/batch1b/pacing.py`. Tests: `tests/spikes/batch1b/test_pacing.py` (17 tests, 5 marked `slow`). Raw numbers: `spikes/batch1b/pacing_results.json` (every run, with machine state before it). Full suite after this task: 278 passed.

Units: 1 MB = 10^6 bytes. RSS comes from `/proc/<pid>/status` (`VmRSS`, `VmHWM`). Tables show min / median / max over 3 repeats unless stated. Every repeat ran in a fresh Main_Process (a subprocess), which spawned its own worker with the `spawn` start method.

**These numbers are for this one laptop only. No claim is made about other machines.**

## Validity of the timings (not run "alone" in the strict sense)

The task asked for the runs to execute alone. I could not close the IDE and browser: Kiro, Chrome and the desktop shell were running throughout, using roughly 1.3 cores between them. Before each of the 80 child measurements I recorded MemAvailable (2.7 to 3.2 GB) and the 1-minute load average (3.6 to 8.2 on 4 CPUs, i.e. other load was present, partly from the measurement itself). I started no other test or build during the suite. Run-to-run spread is reported so you can judge it: for the large model it is about ±10 percent, and one of 3 `large full_K50` runs was 75 percent faster than the other two with no cause found.

## What was built

- Worker (`spawn`): steps the model, sends enveloped tuples `(type, run_id, seq, step, payload)`. Semantics as in the design: control row k is applied at state k; TELEMETRY every 10 steps (50 Hz sim time at dt 0.002); STATE_CHECKPOINT (`mjSTATE_INTEGRATION`) at step 0 and every 500 steps (1.0 s); CONTROL_INPUT every step. It waits for START, polls a command queue (PAUSE, RESUME, STOP) every step and while stalled, and sends RUN_STATUS acknowledgements and a WORKER_EXIT with its own statistics (CPU time, stall time, RSS, `VmHWM`).
- Queues: bounded `multiprocessing.Queue`, design bounds: telemetry 500, checkpoint 64, control 4096, status 64. Control and checkpoint block (stall) when full. Telemetry is dropped when full, and its Sequence_Number is still consumed.
- Receiver in the main process: one thread per queue. It checks run_id, per-type seq gaps, per-row CONTROL_INPUT step gaps and maps telemetry seq gaps to a Step_Index range. It writes into numpy rings sized for 20 s plus one checkpoint interval (the retention rule itself is task 3.4, not repeated here). An optional freeze + `np.savez` copies the window to read memory during a capture.
- Main thread: a 10 ms timer; its lateness is the "event loop latency" proxy.
- Models: `tiny_diffdrive.xml` and the 500-body synthetic model from `buffer_memory.py` (`large_mjcf()`, nu 200, state 5218 floats, telemetry 1010 columns).

**Deviation from the design: telemetry drops the newest sample, not the oldest.** A `multiprocessing.Queue` producer cannot remove entries already queued. Gap detection is identical, but when the monitor falls behind it would show older telemetry. Drop-oldest needs a different transport (a shared ring or a producer-side pending buffer). Not built.

**Control rows must be copied before `put`.** `mp.Queue` pickles in a background feeder thread, so reusing a buffer corrupts queued messages. The worker copies every row and batch (included in all timings).

## (1) and (2) Throughput and recording overhead (as fast as possible)

Steps per second measured in the worker loop (wall time excludes the final flush). tiny: 100,000 steps per run, large: 10,000 steps per run. All modes compute the same control pattern (`np.sin` per step) and poll the command queue every step.

| Mode | tiny steps/s | tiny overhead vs none | large steps/s | large overhead vs none |
| --- | --- | --- | --- | --- |
| none (no recording) | 16,690 / 16,700 / 21,990 | | 409 / 463 / 506 | |
| compute_only (extract telemetry, checkpoints, copy ctrl; send nothing) | 12,080 / 12,610 / 14,540 | 24 percent | 410 / 438 / 439 | 5 percent |
| full, 1 control message per step (K=1) | 2,380 / 2,797 / 2,844 | 83 percent | 351 / 352 / 415 | 24 percent |
| full, batches of 10 rows (K=10) | 4,290 / 5,176 / 5,298 | 69 percent | 454 / 456 / 458 | about 2 percent (inside the noise) |
| full, batches of 50 rows (K=50) | 4,626 / 6,156 / 6,711 | 63 percent | 407 / 428 / 748 | 8 percent (inside the noise, one outlier) |

Overhead is computed from the medians. Equivalent speed relative to real time (median): tiny none 33x, full K=1 5.6x, K=10 10.4x, K=50 12.3x; large none 0.93x, K=1 0.70x, K=10 0.91x, K=50 0.86x.

Command polling is itself expensive on the tiny model. With `cmd_poll_every=50` instead of 1 the no-recording baseline is 32,000 / 33,550 / 35,400 steps/s against 16,700 with a poll every step: the per-step `Queue.empty()` poll syscall costs about half of the tiny model's step rate. On the large model it is not visible. Measured with no recording only (3 runs); I did not measure it combined with recording.

Reading the table:

- For the tiny model the cost is almost all message handling, not data extraction (compute_only loses 24 percent, full K=1 loses 83 percent). One pickled message per step costs about 20 µs to serialize on the sender (see (5)) plus the queue lock, the feeder thread wake-up and GIL contention with the stepping loop.
- For the large model, steps are slow (about 2.2 ms each), so the same per-message cost is a small fraction. Telemetry and checkpoint extraction in Python cost about 5 percent.
- Batching the control framing helps the tiny model by 1.9x (K=10) and 2.2x (K=50) and costs nothing measurable for the large model. K=50 is not clearly better than K=10 here.
- End-to-end rate (until the receiver finished) is within 1 to 3 percent of the worker rate in every run; the drain after the worker ends took 0.03 to 0.06 s.

CPU use (user + system, fraction of one core over the run; includes the feeder thread, so can exceed 1.0):

| Run | worker | main |
| --- | --- | --- |
| tiny none | 0.99 | 0.01 |
| tiny full K=1 (as fast) | 0.98 / 1.08 / 1.11 | 0.41 / 0.45 / 0.46 |
| tiny full K=10 (as fast) | 0.91 / 0.96 / 1.04 | 0.26 / 0.28 / 0.31 |
| tiny full K=50 (as fast) | 0.87 / 1.03 / 1.03 | 0.16 / 0.20 / 0.20 |
| large full K=1 (as fast) | 1.05 / 1.08 / 1.11 | 0.11 / 0.12 / 0.13 |
| tiny real time, full K=1 (60 s) | 0.42 / 0.51 / 0.55 | 0.17 / 0.21 / 0.23 |
| tiny real time, no recording (1 run) | 0.31 | 0.03 |
| large real time, full K=1 (60 s) | 1.08 / 1.10 / 1.11 | 0.11 / 0.12 / 0.12 |

A normal consumer never stalled the worker in any of the throughput or real-time runs (control and checkpoint stall time 0.0 s in all 45+ runs), including tiny full K=1 at about 2,800 messages per second.

## (3) Real-time pacing (Requirements 13.3 and 27.3)

Pacing: the worker keeps an absolute schedule (`t0 + k·dt`) and sleeps when ahead by more than 0.4 ms; if it falls behind it runs unpaced until it catches up. Wall-clock limit 60 s; real-time factor = sim time advanced / wall time per 5 s interval, interpolated from samples taken every 0.1 s in the worker. 11 or 12 complete intervals per run.

| Model (full recording, K=1) | overall factor | per-5 s factors | max deviation from 1.0 | within Req 13.3 (10 percent)? |
| --- | --- | --- | --- | --- |
| tiny, run 1 | 1.0000 | 0.9995 to 1.0002 | 0.0005 | yes |
| tiny, run 2 | 1.0000 | 0.9998 to 1.0001 | 0.0002 | yes |
| tiny, run 3 | 1.0000 | 0.9997 to 1.0003 | 0.0003 | yes |
| large, run 1 (20,496 steps, wall limit hit at 60 s) | 0.683 | 0.842, 0.783, 0.764, 0.742, 0.727, 0.722, 0.638, 0.636, 0.650, 0.576, 0.528, 0.587 | 0.472 | no |
| large, run 2 (22,007 steps) | 0.732 | 0.883 down to 0.674, mostly 0.68 to 0.70 late | 0.326 | no |
| large, run 3 (22,154 steps) | 0.738 | 0.852 down to 0.679, mostly 0.68 to 0.69 late | 0.321 | no |
| tiny, no recording (1 run) | 1.0000 | 0.9999 to 1.0001 | 0.0001 | yes |

- The tiny model holds real time to within 0.05 percent in every interval. The Req 13.3 target (10 percent) is met with a wide margin for this model, with recording at K=1.
- The large model cannot keep real time on this machine at all. Even in as-fast mode with no recording it reaches 0.93x median (0.82 to 1.01x), and with K=1 recording 0.70x. Req 13.3 only applies "when the Reference_Machine can sustain that rate", so this is not a violation, but the UI would need to show the achieved factor. Max sustainable factor, as-fast, large model: 0.70x (K=1) or 0.91x (K=10) with recording, 0.93x without.
- In the real-time large runs the factor drifts down over the 60 s (0.84 early, about 0.6 late in run 1). I did not find out why (candidates: more contacts as the limbs move, CPU clock behaviour). Not investigated.
- Worker RSS and main RSS in these runs are given in (6).

## (4) Queue bound behaviour and stalls

Normal consumer: no stalls and nothing dropped, as above (including telemetry: `dropped_by_worker` was 0 in every normal run).

Slow consumer (tiny model, as fast, design bounds, 12,000 steps, 3 runs). The control consumer sleeps 0.5 ms per message, the telemetry consumer 20 ms per message:

| Item | Result |
| --- | --- |
| Worker blocked on a full CONTROL_INPUT queue | 3.7 / 3.8 / 4.2 s (events 3,846 to 6,323) of a 6.6 to 9.0 s loop |
| Control rows received | 12,000 of 12,000 in all 3 runs, no seq gap, no step gap |
| STATE_CHECKPOINT | 24 of 24, no gaps |
| Telemetry sent / dropped by the worker | 821 to 926 sent, 274 to 379 dropped of 1,200 |
| Telemetry seq gaps detected by the receiver | 244 to 268 ranges covering 272 to 377 missing messages, each mapped to a Step_Index range |

The detected missing count was 0 to 2 lower than the drop count (310/310, 274/272, 379/377) when the last telemetry samples were dropped: a trailing drop is only visible when a later message arrives. The receiver can close this by comparing its counts with `seq_sent` in WORKER_EXIT (it contained the true totals in every run). A Gap in control or checkpoint never occurred.

Slow checkpoint consumer. At the design bound (64) a 50 ms consumer did not stall the worker (checkpoints are produced only about 5 times per wall second even as fast, tiny model; stall 0.0 s in 3 runs). To show the checkpoint policy I used bound 4 and a 0.5 s consumer, 8,000 steps: stall time 1.3 / 3.5 / 3.6 s (9, 11, 11 stall events), 16 of 16 checkpoints received with no seq gap, 8,000 of 8,000 control rows.

Queues at their bounds (consumers held until the worker first stalls, then released; 3 runs per model): the control queue (4096) fills first, after 4,096 steps, which is 8.2 s of simulated time at dt 0.002; at that moment telemetry had 410 queued (of 500) and checkpoints 9 (of 64), so the telemetry and checkpoint bounds are never reached together with the control bound under these rates. The stall lasted 0.21 to 0.22 s of wall time once the consumers were released. After release, all 20,000 (tiny) or 6,000 (large) rows arrived with no gap.

Memory with queues full (worker RSS, sampled from `/proc` by the main process while stalled): tiny 58.7 / 58.7 / 58.9 MB against 57.8 MB simulating (+1 MB); large 81.8 / 81.9 / 81.9 MB against 72.5 MB simulating (+9.4 MB, about 4,096 control rows of 1.8 KB plus 410 telemetry of 8.3 KB). Queued data waits in the producer's feeder buffer, so it counts toward the worker, and the main process stayed at 53.4 to 53.8 MB (nothing received yet).

## (5) Per-message serialization cost

`ForkingPickler.dumps` / `pickle.loads` of the exact tuples, 3,000 reps, in-process (microseconds; the first row includes interpreter warm-up and reads about 2x high, so treat nu 2 / K=1 as about 20 µs):

| Message | bytes | dumps per row | loads per row |
| --- | --- | --- | --- |
| CONTROL_INPUT nu 2, K=1 | 202 | about 20 (first run 45) | 9.4 |
| CONTROL_INPUT nu 2, K=10 | 494 (49 per row) | 2.6 | 1.1 |
| CONTROL_INPUT nu 2, K=50 | 1,460 (29 per row) | 0.59 | 0.23 |
| CONTROL_INPUT nu 2, K=100 | 2,660 (27 per row) | 0.27 | 0.13 |
| CONTROL_INPUT nu 200, K=1 | 1,789 | 20.5 | 8.1 |
| CONTROL_INPUT nu 200, K=10 | 16,337 (1,634 per row) | 3.2 | 1.2 |
| CONTROL_INPUT nu 200, K=50 | 80,669 | 0.83 | 0.33 |
| CONTROL_INPUT nu 200, K=100 | 161,069 | 0.53 | 0.25 |
| TELEMETRY tiny (18 cols) / large (1010 cols) | 322 / 8,262 | 20 / 21 per message | 8.6 / 8.1 |
| STATE_CHECKPOINT tiny (60) / large (5218) | 669 / 41,934 | 21 / 32 per message | 7.7 / 11.3 |

The fixed cost is about 20 µs per message regardless of size up to 8 KB, so the per-step message is dominated by per-message overhead, and batching removes most of it. Batched messages carry an explicit `int64` step id per row (8 bytes per row, included above). Control is still recorded at every step; the receiver checks the step ids in each batch, so a lost batch or a hole inside a batch is a detected step gap (unit tested). Costs of batching: the newest up to K-1 control rows are not yet sent when the worker dies, which adds to tail loss (task 3.6 measures tail loss; not repeated here), and the queue bound of 4096 messages then holds 4096·K rows.

## (6) Memory (RSS, MB)

Main_Process here does not load a model (it holds only the rings), so it is 52 to 54 MB at idle, mostly numpy and mujoco imports. Worker numbers come from `/proc/<pid>` sampled by the main process every 0.5 s and from the worker's own `VmHWM`.

| Stage | tiny | large |
| --- | --- | --- |
| Worker at ready (model loaded, idle) | 57.5 / 57.5 / 57.5 | 71.0 / 71.1 / 71.1 |
| Worker simulating, recording | max 57.8 / 57.8 / 57.9 | max 72.5 / 72.6 / 72.6 |
| Worker `VmHWM` at end | 57.8 / 57.8 / 57.9 | 72.5 / 72.6 / 72.6 |
| Worker with queues full (control bound) | 58.7 / 58.7 / 58.9 | 81.8 / 81.9 / 81.9 |
| Main idle (before worker start) | 53.0 / 53.3 / 53.3 | 53.1 / 53.2 / 53.2 |
| Main after worker ready | 53.5 / 53.7 / 53.8 | 53.3 / 53.4 / 53.4 |
| Main after a 25 s run (rings filled) | 54.1 / 54.4 / 54.4 | 80.6 / 80.6 / 80.7 |
| Main during capture (freeze + `np.savez`), `VmHWM` | 54.8 / 55.0 / 55.1 | 123.3 / 123.3 / 123.4 |

Ring size (20 s window): tiny 0.33 MB, large 26.3 MB (same layout and size as task 3.4). The capture here freezes the rings and writes `np.savez` (26.25 MB file for the large model, 0.41 MB for the tiny model); the large-model capture adds 26.4 MB at freeze and peaks 42.7 MB above the post-run RSS. It does not include the post-event arrays or the pre/post concatenation that task 3.4 measured (3.4 peak 189 MB, with the model loaded in the same process), so the two peaks are not like-for-like. Worker plus main at the large-model capture peak: 72.6 + 123.3, about 196 MB, far under the 1.5 GB proposal of Requirement 27.4; FastAPI, uvicorn and the browser are not included.

## (7) Responsiveness proxy and command latency (Requirement 27.2)

Main-thread 10 ms timer lateness while the receiver threads handle full-rate traffic (all 3 runs of each scenario):

| Condition | mean | p99 | max |
| --- | --- | --- | --- |
| main process idle, no worker (3 x 5 s) | 0.21 to 0.27 ms | 1.6 to 1.9 ms | 2.6 to 3.3 ms |
| tiny, as fast, no recording | 0.14 to 0.21 ms | 1.4 to 1.6 ms | 2.3 to 4.3 ms |
| tiny, as fast, full K=1 (2,800 msg/s) | 0.40 to 0.62 ms | 3.4 to 5.3 ms | 8.5 to 28 ms |
| tiny, as fast, full K=50 | 0.24 to 0.42 ms | 1.7 to 2.9 ms | 4.1 to 7.7 ms |
| tiny, real time, full K=1 | 0.27 to 0.47 ms | 2.7 to 4.0 ms | 11.7 to 16.6 ms |
| large, real time, full K=1 | 0.22 to 0.27 ms | 1.8 to 2.3 ms | 8.6 to 10.1 ms |

The worst single late tick in any measured run was 28 ms (tiny, as fast, K=1). This is a thread in one process; a FastAPI event loop under the same GIL would see similar delays in the receiver's thread-switching (the default switch interval is 5 ms). No uvicorn, HTTP or WebSocket traffic was running.

Command-to-effect latency: from `Queue.put(cmd)` in the main process until the worker's acknowledgement has been received by the main process receiver. The worker acknowledges PAUSE when it has stopped stepping and STOP when it will not step again. 5 PAUSE / RESUME pairs and a STOP per run, 3 runs per case, so 15 PAUSE / RESUME samples and 3 STOP samples per case (ms, min / median / max):

| Case | PAUSE | RESUME | STOP |
| --- | --- | --- | --- |
| tiny, as fast | 0.44 / 2.8 / 6.3 | 1.4 / 3.4 / 7.9 | 4.8 / 6.8 / 7.1 |
| tiny, real time | 0.57 / 2.4 / 8.3 | 1.1 / 3.8 / 16.1 | 5.5 / 6.3 / 10.7 |
| large, as fast | 0.43 / 1.3 / 4.6 | 2.1 / 4.3 / 7.8 | 2.7 / 3.4 / 4.5 |
| large, real time | 0.47 / 1.7 / 4.6 | 1.6 / 2.5 / 4.8 | 3.1 / 3.1 / 6.7 |
| tiny, as fast, slow control consumer (worker mostly stalled) | 0.49 / 2.3 / 9.4 | 2.0 / 4.9 / 13.1 | 3.0 / 8.5 / 13.4 |
| tiny, as fast, batches of 50 | 0.50 / 2.0 / 5.8 | 1.1 / 3.7 / 5.2 | 2.3 / 3.5 / 10.5 |

The worst case in all 198 samples (6 cases x (15 PAUSE + 15 RESUME + 3 STOP)) is 16 ms, against the 500 ms target of Requirement 27.2. In every PAUSE sample no control row beyond the paused step reached the receiver afterwards (the check runs in the full-recording cases). While the worker was stalled on a full queue it still processed the commands (slow consumer row). Not measured: the hop from the receiver to a browser (HTTP, WebSocket, rendering), and what the user sees while a large backlog of queued messages is still being consumed after a PAUSE; the sink took 0.03 to 0.06 s to drain in the normal runs.

## Proposals (not applied; for the user's decision)

All values below are proposals for this machine class, pending approval, and remain configurable.

- Queue bounds: keep the design initial bounds, telemetry 500 (droppable), checkpoint 64, control 4096, status 64. With a normal consumer no queue ever filled; with a slow consumer the control stall policy lost nothing, and the largest queued memory at the bounds was about 9 MB above the worker's running RSS for the 200-actuator model. A bound of 4096 control messages is 8.2 s of simulated time at dt 0.002, which is long enough to absorb receiver pauses and short enough to keep the memory small. Stall events are rare enough in normal use that a stall counter and a UI warning make sense.
- Telemetry rate 50 Hz: keep. Cost on the tiny model is bound up in the 24 percent extraction cost (not separated), so I have no evidence that it is the main cost; the cost of per-step control messages is much larger.
- Checkpoint interval 1.0 s: keep. Checkpoint messages are about 5 per wall second at most (as-fast tiny), 42 KB each for the large model; stalls from checkpoints did not occur at the design bound.
- Control framing: one message per step is fine in real-time mode on this machine (tiny: worker 0.51 of a core, no stalls, factor within 0.05 percent). In as-fast mode it costs the tiny model 83 percent of its speed; batching 10 rows halves that. A batch size of 10 rows (20 ms of sim time) is a candidate for as-fast mode only, at the price of a larger tail loss on a crash (to be quantified in 3.6). A decision for the user.
- Command polling: poll every 10 to 50 steps rather than every step. Per-step polling halves the tiny model's no-recording speed (16,700 vs 33,550 steps/s with poll 50). At 500 steps/s real-time a poll every 50 steps is at most 100 ms of added command delay on top of the measured few ms, still inside 500 ms; every 10 steps (20 ms) is a safer pick. I measured only 1 and 50.
- Large models: show the achieved real-time factor in the UI. The 500-body model cannot reach real time here (0.93x with no recording). The 10 percent target is met only for models the machine can sustain.
- Telemetry transport: decide whether drop-newest (what mp.Queue allows) is acceptable or whether a drop-oldest transport is worth building.

## Limits of this evidence

- One laptop, with the IDE and a browser running (see "Validity"). Timing numbers have a spread of about ±10 percent on the large model, and ±25 percent on the tiny as-fast figures (e.g. none: 16,700 median, 21,990 max).
- Two models only: the tiny fixture, and one synthetic 500-body model with almost no contacts, no sensors and no meshes. Models with many contacts or sensors would change both step time and telemetry cost.
- The tiny-model recording overhead is mostly message-handling cost in Python; a faster transport (shared memory, a single pipe with manual framing) was not tried.
- The telemetry contact summary uses at most 16 contacts per sample. The extraction cost (compute_only) is not split between telemetry rows, `mj_getState` and copying.
- Real-time factor was measured in the worker (its own clock). The receiver's view of timing was not measured.
- The receiver does no detector, grouping or capture logic during these runs. The capture memory figure is a freeze plus `np.savez` after the run, not a capture during a running stream.
- Worker death, tail loss and crash evidence are task 3.6 and were not measured.
- No FastAPI, uvicorn, WebSocket, browser or 3D viewer traffic. The event-loop proxy is a plain thread timer.
- Replay, comparator and any Batch 1A behaviour are unchanged and untouched.
- Telemetry is dropped newest-first; drop-oldest was not built (see above).
- Model file changes: none to earlier batches. `pyproject.toml` already registered the `slow` marker, so it was not edited.
