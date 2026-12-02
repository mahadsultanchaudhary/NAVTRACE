# Batch 1A notes: replay drift and limitations (task 1.11)

All numbers below were measured by `spikes/batch1a/measure_drift.py` (raw output in
`spikes/batch1a/drift_results.json`) using the existing spike modules, unchanged.
Re-run with `.venv/bin/python -m spikes.batch1a.measure_drift` (about 35 s).
See "Checkpoint 2 decisions" at the end for what the user approved. Where sections 1 to 8
still say "assumed" or "pending", the final section supersedes them. Measured data is unchanged.

## 1. Environment (pinned and measured)

| Item | Value |
| --- | --- |
| MuJoCo | 3.17.0 (`mujoco.mj_versionString()` and `mujoco.__version__`; also in `requirements-batch1a.lock.txt`). The version pin is still pending user approval. |
| NumPy | 2.5.5 |
| Python | 3.12.3 |
| OS | Linux-7.0.0-44-generic-x86_64-with-glibc2.39 (release 7.0.0-44-generic) |
| Architecture | x86_64 |
| CPU | Intel(R) Core(TM) i5-7300U CPU @ 2.60GHz (from `/proc/cpuinfo`) |
| Model | `tests/fixtures/models/tiny_diffdrive.xml`: free-joint base, two velocity-actuated wheel hinges, floor, one blocking wall, timestep 0.002 s, integrator implicitfast |
| State signature | `mjSTATE_INTEGRATION`, 60 values for this model (`mjSTATE_FULLPHYSICS`: 18 values) |

## 2. Method

1. Build a scripted control sequence of N steps. Run `save.record()` once in the measuring
   process. It steps the model once and captures measurements (12 signals per step),
   the `ctrl` row of every step and an `mjSTATE_INTEGRATION` checkpoint at step 0 and
   every 1.0 s (500 steps). `save.save()` writes `metadata.json` and `recording.npz`.
2. Replay in a fresh `spawn` process (`replay.replay_in_fresh_process`). The child reads only
   the checkpoint and the `ctrl` array, verifies the model hash and MuJoCo version,
   recompiles, `mj_resetData`, `mj_setState(mjSTATE_INTEGRATION)`, `mj_forward`, and steps
   with the recorded `ctrl` in order. It never reads the recorded measurements.
3. `compare.compare()` gives the maximum absolute and RMS difference per signal over the
   compared Step_Index range, and the first Step_Index beyond tolerance.
4. For each scenario the replay starts from: step 0, the middle checkpoint, and the last
   checkpoint. Replays at later checkpoints compare only the steps from that checkpoint on.
5. Variants: no warm start (`no_warmstart.py`, `mjSTATE_FULLPHYSICS`, fresh process), and
   `mjSTATE_PHYSICS` only (in the measuring process, see 5.3), and environment variation (5.4).

Index convention (approved by the user at Checkpoint 2): Step_Index k is the state after k physics
steps. Measurement row k is the state at Step_Index k (N+1 rows). `ctrl` row k is applied to
the state at Step_Index k and produces state k+1 (N rows). A checkpoint at step n is the
state at Step_Index n. Measurements are computed from `qpos`, `qvel` and `time` only, so
they are a pure function of the state.

## 3. Scenarios

| Scenario | Steps | Control script | Contact summary (from a separate pass with the same controls) |
| --- | --- | --- | --- |
| A, forward 30 s | 15000 | both wheels at 20 rad/s constantly | wall contact on 11976 steps (23.95 s), max wall normal force 88.8 N, max 9 simultaneous contacts, base stops at x = 1.801 |
| B, contact-heavy 30 s | 15000 | 6 s straight at the wall, then seeded (seed 1) random segments of 0.3 to 2 s, each wheel from {-20, -10, 0, 10, 20} rad/s: stops, starts, reversals, turns | wall contact on 1868 steps (3.74 s), max wall normal force 88.8 N, any contact on 10411 steps, max 9 contacts, final base (x, y) = (-0.680, 0.831) |
| C, contact-heavy 60 s | 30000 | same generator, seed 2 | wall contact on 1653 steps (3.31 s), max wall normal force 88.8 N, any contact on 22420 steps, final base (x, y) = (3.461, -5.017). |

Limits of the contact descriptions: the "contact" pass counts steps, and the friction-force
count in `drift_results.json` is per contact, not per step, so it is not quoted here.
"Sliding" was not measured directly (no slip speed was computed). Wheel and chassis
sliding on the floor and the wall happens in B and C, in the sense of friction-limited
contact forces, but this was not quantified.

## 4. Drift with the full `mjSTATE_INTEGRATION` checkpoint (the design's approach)

Every replay below was in a fresh process, same machine, same MuJoCo and Python, default
OMP and hash settings. Status is the comparator result with the default tolerances.

| Scenario | Replay start | Compared steps | Status | Worst max abs diff over all 12 signals | Worst RMS | Rows bitwise equal |
| --- | --- | --- | --- | --- | --- | --- |
| A | step 0 | 0 to 15000 | Matched | 0.0 | 0.0 | 15001 of 15001 |
| A | middle checkpoint (step 7500) | 7500 to 15000 | Matched | 0.0 | 0.0 | 7501 of 7501 |
| A | last checkpoint (step 15000) | 15000 to 15000 | Matched | 0.0 | 0.0 | 1 of 1 |
| B | step 0 | 0 to 15000 | Matched | 0.0 | 0.0 | 15001 of 15001 |
| B | middle checkpoint (7500) | 7500 to 15000 | Matched | 0.0 | 0.0 | 7501 of 7501 |
| B | last checkpoint (15000) | 15000 to 15000 | Matched | 0.0 | 0.0 | 1 of 1 |
| C | step 0 | 0 to 30000 | Matched | 0.0 | 0.0 | 30001 of 30001 |
| C | middle checkpoint (15000) | 15000 to 30000 | Matched | 0.0 | 0.0 | 15001 of 15001 |
| C | last checkpoint (30000) | 30000 to 30000 | Matched | 0.0 | 0.0 | 1 of 1 |

Per-signal maximum and RMS drift: 0.0 for every one of the 12 signals (sim_time, base_x,
base_y, base_z, base_yaw, lin_vel_x, lin_vel_y, lin_vel_z, left_wheel_qpos,
right_wheel_qpos, left_wheel_qvel, right_wheel_qvel) in every row of the table. The
per-signal table is therefore the same all-zero table in all nine cases; the per-signal
values are in `drift_results.json`. The "last checkpoint" rows compare a single state, so
they show only that the restored state reads back the same, not drift.

Restoring from step 0 and from a later checkpoint gave the same result (exact zero) in all
three scenarios, including the 60 s run with contacts.

## 5. Variants

### 5.1 Checkpoint without the warm start (`mjSTATE_FULLPHYSICS`, fresh process)

`mjSTATE_FULLPHYSICS` holds time, `qpos`, `qvel`, `act`. It omits the warm-start
accelerations (`qacc_warmstart`) and user data that `mjSTATE_INTEGRATION` includes. Replay
used the same recorded `ctrl`.

| Scenario | Replay start | Status | Worst max abs diff | Worst RMS | First step beyond tolerance |
| --- | --- | --- | --- | --- | --- |
| A | step 0 | Matched | 0.0 | 0.0 | none |
| A | middle (7500) | Matched | 4.26e-14 (lin and wheel velocity) | 3.08e-15 | none |
| B | step 0 | Matched | 0.0 | 0.0 | none |
| B | middle (7500) | Matched | 3.24e-09 (base_yaw) | 2.01e-10 | none |
| C | step 0 | Matched | 0.0 | 0.0 | none |
| C | middle (15000) | **Different** | 8.26 (right_wheel_qvel) | 0.0848 | step 28315 (lin_vel_y), 28332 (base_yaw), 28570 (base_x) |

Scenario C, per signal (max abs / RMS): base_x 0.131 / 0.0178, base_y 0.289 / 0.0410,
base_z 0.0529 / 0.0040, base_yaw 1.47 / 0.0738, lin_vel_x 0.869 / 0.0446, lin_vel_y 1.10 /
0.0848, lin_vel_z 0.968 / 0.0488, left_wheel_qpos 0.0062 / 0.00069, right_wheel_qpos
0.0135 / 0.0013, left_wheel_qvel 0.381 / 0.0156, right_wheel_qvel 8.26 / 0.0707, sim_time 0.
Scenario B middle, per signal max abs: between 2.2e-11 (right_wheel_qpos) and 3.24e-09
(base_yaw); all within the default tolerances.

Reading: at step 0 the warm start is zero (a reset state), so the result is identical, as
measured. A mid-run checkpoint without the warm start starts the solver from a different
initial guess. The effect was about 1e-14 in A, about 1e-9 in B, and in C it grew until the
trajectories visibly separated (about 13.3 s of simulated time after the restore, at step
28315 of 30000; the divergence is large). The mechanism was not investigated beyond
this measurement; it is consistent with contact-driven sensitivity amplifying a tiny
difference, but that explanation is not proven here. The result confirms that the
signature matters: the design's choice of `mjSTATE_INTEGRATION` is supported, and one
scenario shows an omission is not harmless.

### 5.2 Nature of this evidence

The no-warm-start difference is an initial perturbation of roughly solver-tolerance size
(near 1e-9 or smaller in B). It is the only perturbation of this kind measured. It is
not a measurement of cross-machine or cross-version difference (see section 7).

### 5.3 `mjSTATE_PHYSICS` (no time, no warm start), in the measuring process

`mjSTATE_PHYSICS` is `qpos`, `qvel`, `act` and does not include time (checked:
`mjSTATE_PHYSICS & mjSTATE_TIME` is 0, `mjSTATE_FULLPHYSICS & mjSTATE_TIME` is nonzero).
After restoring from the middle checkpoint, `data.time` was 0.0 instead of the recorded
15.0 (A, B) or 30.0 (C), so the `sim_time` signal differs by that offset. The other signals'
worst differences in B matched the FULLPHYSICS result (3.24e-9 for yaw), as expected.
In C the same divergence appeared (max base_x difference 0.131 m). The yaw difference of
6.27 in C in this particular output is mostly a 2*pi wrap: this variant used a plain
subtraction, not the comparator's wrapped angle (the comparator gives 1.47 for FULLPHYSICS).
This variant ran in the measuring process rather than a fresh process, which should not
matter for physics but means it is a weaker test than 5.1. Conclusion: time must be part of the
restored state, which `mjSTATE_INTEGRATION` includes.

### 5.4 Environment variation (scenario B replayed from step 0 in a fresh process)

`OMP_NUM_THREADS` and `PYTHONHASHSEED` were set in the parent environment before the
`spawn` child started, so the child inherited them.

| OMP_NUM_THREADS | PYTHONHASHSEED | Status | Worst max abs diff | Rows bitwise equal |
| --- | --- | --- | --- | --- |
| 1 | 0 | Matched | 0.0 | 15001 of 15001 |
| 4 | 0 | Matched | 0.0 | 15001 of 15001 |
| 1 | 12345 | Matched | 0.0 | 15001 of 15001 |
| 8 | random | Matched | 0.0 | 15001 of 15001 |

Limits: this machine reports 4 logical CPUs (`nproc`); the model is tiny, so MuJoCo is unlikely to
benefit from or use multiple threads (not verified). The test therefore shows insensitivity to these environment variables for this model;
it does not test multithreaded MuJoCo (`mujoco.rollout` or a thread pool), a different
BLAS, a different compiler or a different CPU instruction set. Those were not tested.

## 6. Inputs other than `ctrl`

None were needed. `save.record()` raises if `mocap`, `xfrc_applied` or `qfrc_applied` is
nonzero (or mocap differs from the model's initial pose) at any step. All three scenarios
ran without that error, and the fixture has no mocap bodies. Replay from `ctrl` alone
reproduced exactly. Other input arrays such as `qpos`-level pokes, `userdata` writes,
`eq_active` or option changes during a run were not checked, because the built-in
profiles do not use them. The Flight_Recorder must keep asserting this for the real
examples.

## 7. Replay_Tolerances (OQ-19; same-environment values approved at Checkpoint 2)

Same machine, same MuJoCo version, same Python and NumPy:

* Keep the OQ-19 values: base position 1e-6 m, joint positions and yaw 1e-6 rad.
* Velocities 1e-5 (m/s, rad/s) and sim_time 1e-9 s. These two were my
  proposals, not in OQ-19, and were approved at Checkpoint 2. Rationale: velocity is a finite difference of
  position over 0.002 s, so it amplifies position noise (a factor of about 10 was
  chosen). sim_time is an accumulated count of timesteps: it is `n * 0.002` summed in
  floating point, so equal step counts give equal values; 1e-9 is arbitrary but far
  above floating-point noise and far below one step.
* Justification: with the full integration state, drift was exactly 0.0 in all 9
  replay cases and 4 environment variations. The tolerances are therefore not tight
  against anything measured. They leave room for platform-level numerical noise on the
  same machine (for example a different NumPy or a BLAS change). The measured evidence
  does not tell whether 1e-6 is the right amount of room; it is the existing proposal and
  was not narrowed.

Different machine, CPU, OS or MuJoCo version (the old OQ-19 proposal of 0.01 m and 0.01 rad is NOT used, see the last section):

* **No cross-environment measurement was made.** Exact-zero drift on one machine and one
  version is not evidence of identity across platforms, and no such claim is made.
* The only perturbation data available is section 5.1: initial differences of 1e-14 to
  1e-9 stayed within 1e-6 over 15 s in A and B but grew to O(1) (up to 0.13 m of base_x,
  1.5 rad of yaw) over 15 s in contact-heavy C. If real cross-platform differences behave
  like that, 0.01 m and 0.01 rad cannot be expected to hold for long contact-heavy
  windows. Proposal is to keep 0.01 as a configurable default, but label the result with
  the differing environment and say numerical differences are expected (as design
  Requirement 22.7 already says), and not describe a cross-environment Matched as
  verification. Whether to report "Matched with a note" at all in that case is a
  user decision I recommend revisiting once a second environment can be tested.
* Short windows or low-contact runs probably stay close; that is a hypothesis and is not
  measured.

## 8. Limitations

* One tiny model (a base body and two wheel bodies). No complex contacts, no mesh geoms, no
  tendons, no equality constraints, no sensors, no flex or other plastic or history state, no
  `userdata`, no actuator activation (`act` is empty) and no plugins.
* One machine, one OS, one MuJoCo build, one Python and NumPy. No cross-environment run.
* Original and replay both ran on this machine in the same session, started from the same
  Python environment. Second-run determinism across reboots and CPU frequency states was
  not examined.
* Scripted controls are open-loop. The real profiles are closed-loop (Waypoint_Follower),
  but replay uses recorded `ctrl`, so control logic is not exercised.
* The contact-heavy scripts produce only about 3 to 4 s of wall contact in 30 to 60 s.
  Some contact (the floor) is present on most steps. No test with many bodies in contact.
* Sliding was not quantified (section 3).
* Fixture layout assumptions in `save.measure`: the base is the first body with a free joint
  at `qpos[:7]`, wheels are the next two scalar joints at `qpos[7:9]` and `qvel[6:8]`, and
  there are exactly two actuators. Another model needs a different `measure` (the
  real telemetry will).
* `save.measure` uses `qpos`/`qvel`/`time`, so measurements are a pure function of state.
  The comparison therefore tests state reproduction, not derived quantities such as contact
  forces or sensor readings, which were not compared.
* Nominal windows: the 20 s pre-event and 10 s post-event windows and the 1.0 s checkpoint
  interval are proposals. The retained-window test used 2 s scaled windows plus one real
  20 s window (trigger at 25.3 s, post-event 10 s).
* Tolerances for velocity (1e-5) and sim_time (1e-9) and the Step_Index convention are
  assumptions needing approval (sections 2 and 7).
* The checkpoint interval fixes how much extra history is retained: up to one interval
  (1.0 s) beyond the nominal pre-event window (tested in 1.10).
* The spike tests and the measuring script use `.tmp/` under the project for recordings
  and temporary directories (pytest `basetemp`). The measuring script creates `.tmp/drift_*`
  itself; pytest's `--basetemp=.tmp/pytest` is set in `pyproject.toml`. Earlier spike
  tests may assume `.tmp/` exists, which was not re-checked here.
* Restore rejects a model hash or MuJoCo version mismatch rather than attempting a
  best-effort replay. Cross-version behaviour was therefore not measured; the design's
  "different environment" path is not implemented in the spike.
* No timing or memory measurements were taken here (Batch 1B). Replay of 60 s (30000
  steps) took a few seconds, which is a rough observation, not a benchmark.
* The 1.10 "retained window" tests and 1.6 to 1.9 unit tests are correctness checks of
  the pipeline; the measurements in this document are separate.

## 9. Verdict for the Batch 1A criteria

Evidence: `pytest -q` passed (60 tests) at the end of this task, and the measurements above.

| Criterion | Evidence | Met? |
| --- | --- | --- |
| Restored state equals the checkpoint | `test_restore.py::test_restore_equals_saved_checkpoint` (fresh process, checked against the saved checkpoint); 5.1 and section 4 "last checkpoint" rows read back identical | Met for this model |
| Same-machine replay is Matched | Section 4: 9 of 9 cases Matched with exact 0.0 drift, across forward, contact-heavy 30 s and 60 s scenarios, from step 0 and later checkpoints; section 5.4: 4 of 4 environment variations Matched | Met, same machine and one model only |
| A perturbed control gives Different and names the signal | `test_compare.py::test_perturbed_ctrl_is_different_and_named` (passing) | Met |
| SIGKILL and normal-exit variants | `test_terminate_original.py` and `test_retained_window_replay.py` run both (exit codes -9 and 0), restore and replay afterwards in fresh processes | Met |
| Retained window within one interval of nominal | `test_retained_window_replay.py`: retained pre-event duration at least the nominal window and less than one 1.0 s interval beyond it; later-checkpoint replay is treated as partial; short run falls back to step 0 | Met for the tested cases (2 s scaled windows and one 20 s window) |
| Replay does not exceed tolerance | Exact 0.0 drift with the full integration state | Met on this machine |

Criteria not met: none of the listed ones. What this does not establish:

* Cross-environment reproduction (different machine, CPU, OS, MuJoCo version): not tested,
  no claim.
* Replay of models other than the tiny fixture, or with state beyond `mjSTATE_INTEGRATION`
  (for example flex, plugins, user data used by controllers).
* The restored warm-start is essential in at least one scenario: omitting it gave
  8.26 rad/s of wheel velocity difference in scenario C. This supports the design but also
  shows replay in contact-heavy runs is sensitive to small perturbations, which is
  relevant to OQ-19's cross-environment proposal (section 7).

Replay did not exceed tolerance, so Requirement 36.8's stop condition is not triggered.
Open items for user decision: the Step_Index convention, velocity and sim_time tolerances,
the OQ-19 cross-environment value and wording, and the MuJoCo version pin.

## 9. Checkpoint 2 decisions (user review of Batch 1A)

1. **Tolerances approved** (`compare.DEFAULT_TOLERANCES`, same environment): position
   1e-6 m (base_x/y/z); joint angle and yaw 1e-6 rad (base_yaw, left/right_wheel_qpos);
   linear velocity 1e-5 m/s (lin_vel_x/y/z) and angular velocity 1e-5 rad/s
   (left/right_wheel_qvel); sim_time 1e-9 s. Yaw uses the wrapped angular difference.
   There is no separate yaw-rate column. `test_approved_tolerances_exact` pins the table.
2. **Step_Index convention approved:** state k is after k steps; control row k produces
   state k+1.
3. **Cross-environment results.** The 0.01 m / 0.01 rad tolerance is not a criterion for
   claiming successful replay and is not used. `compare()` now returns:
   * same MuJoCo version, OS and CPU architecture: "Matched" or "Different" using the
     approved tolerances;
   * any of the three differs: "Environment differs — comparison only". Per-signal
     differences are still computed and reported, but replay verification is not claimed;
   * missing or incompatible evidence (failed replay, model hash mismatch, no step
     overlap, column mismatch, no tolerance for a column): "Replay unavailable". This
     takes precedence over the environment status.
   The replay environment is now measured inside the replay child process
   (`ReplayResult.environment`). `compare()` falls back to the current process only for
   synthetic results that carry none. Limitation: the spike's restore still rejects a
   MuJoCo version mismatch before stepping (so a real replay with a different MuJoCo
   version returns "Replay unavailable"); the environment status is therefore reachable
   in practice for OS or CPU differences and is tested with synthetic environments. No
   cross-environment run was made.
4. **Pytest temp directory:** `.tmp/.gitkeep` and a root `.gitignore` (`.tmp/*`,
   `!.tmp/.gitkeep`, `.venv/`, `__pycache__/`, `.pytest_cache/`) were created. There is
   still no Git repository. Tests were re-run after deleting `.tmp/pytest`.
