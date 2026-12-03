---
inclusion: always
---

# NAVTRACE Decisions That Must Not Be Silently Changed

From section 18 of the product brief. Changing any of these needs an explicit decision by the user.

## Fixed decisions

- Native MuJoCo first. Custom supported model import is a core feature. Built-in examples remain available.
- Exactly three examples: nominal, robust success and failure.
- The recorder captures physics state and controls, not just video or charts.
- Replay must work after the original simulation process has ended.
- Arbitrary imported scripts, binaries and plugins are never executed.
- No ROS 2 requirement in the MVP.
- Do not claim imported models are sandboxed, a detector found a root cause, or replay is deterministic across all platforms.
- Keep the product small enough to build and demonstrate on a modest Linux laptop.

## Removed requirements (do not reintroduce)

Rootless Podman, strict container or security hardening, pip-audit, Trivy, GitHub Actions. Do not add them back, suggest them as tasks or add them as dependencies unless the user explicitly asks.

## Wording rules

- Never describe import validation or imported models as "sandboxed", "isolated" or "secure". Say "basic validation" and warn that it does not make hostile files safe.
- Detector output is an observed condition. State that the cause is not determined; list possible causes only as examples.
- Replay is "tolerance-checked reproduction". Never claim bit-identical replay across versions, CPUs or operating systems.
- Name the supported subset; do not claim arbitrary projects are supported.

## Resolved decision log (user, 1 December 2026)

- Replay starts at the checkpoint at or before the pre-event window start; controls recorded every step (OQ-6, OQ-7 part).
- Local FastAPI service on 127.0.0.1 with vanilla HTML/JS UI; MuJoCo in a separate worker (OQ-10).
- Imported files are copied into managed storage; originals untouched (OQ-11).
- Info and Warning log only unless capture enabled; Critical captures (OQ-16).
- Main process holds the rolling buffer; runtime error is Critical and yields a Partial or Failed incident; timeout is Warning (OQ-17).
- Goal completion per control profile (OQ-18).
- Robust example (OQ-21, OQ-22): hand-placed waypoints, genuine navigation around significant obstacles, collision detection on, minor contact below the Detector_B threshold allowed, no obstacle sensing or planning.
- Restart (OQ-14): saves any in-progress capture as Partial with reason "Restart", closes the old run as Terminated, starts a new run id; separate from replay.
- Incident grouping (OQ-15): during an active window every capture-enabled trigger joins the active incident. After the window a Genuinely_Different_Detector may open a new incident even while a contributor is Recovering. A contributor needs Recovery_Hold (default 2.0 s) first.
- Timed Out: reached only by a Differential_Drive run hitting its limit before the goal; not Failed; Critical incidents captured independently are unchanged.
- URDF actuators via in-memory MjSpec with confirmed wheel joints, contingent on Batch 1B (OQ-1 direction).
- Dependencies: mujoco, numpy, fastapi, uvicorn, defusedxml, pytest, httpx (test only); Hypothesis and Plotly.js optional.
- Checkpoint 2 (OQ-19 resolved): Replay_Tolerances are position 1e-6 m; joint angle and yaw 1e-6 rad (yaw by wrapped difference); linear and angular velocity 1e-5; simulation time 1e-9 s. The 0.01 m / 0.01 rad idea is withdrawn.
- Four comparison outcomes: Matched, Different, "Environment differs — comparison only", Replay unavailable. Matched or Different only when MuJoCo version, OS and CPU architecture all equal the record. A different environment never claims verification.
- Replay never rejects a MuJoCo version mismatch up front. It runs if the model compiles and the state size matches the stored checkpoint, otherwise Replay unavailable.
- Step_Index: state k is after k steps; control row k is applied at state k and produces state k+1; measurement row k is state k.
- Tests write only inside the project: pytest basetemp `.tmp/pytest`, `.tmp/.gitkeep` tracked, rest of `.tmp/` ignored. No Git repo exists yet.
- Batch 1A is ACCEPTED (tiny model, this machine only; no cross-platform or general-model claim). Only Batch 1B is approved next, using only mujoco, numpy and pytest. No recorder, capture or replay work until the user approves it after the Batch 1B report.

## Checkpoint 4 decisions (user, after the Batch 1B review)

- D1 (OQ-1): URDF option U1. Build Requirement 33 as designed. Differential drive only when the compatibility gate passes, otherwise Passive only with reasons. State the supported subset ("two driven wheels about the base y axis"); never claim arbitrary URDF support. Batch 1B proved this for one fixture and its variants only.
- D2 (OQ-2): Binary STL and OBJ only. ASCII STL rejected with a clear NAVTRACE message. `package://` option P1: always rejected in the MVP. `file://` and `http://` always rejected.
- D3 (OQ-7, OQ-8): Numeric placeholders accepted as listed under Open questions, configurable and marked pending.
- D4: Buffer-limit shorter window gives Partial, with replay Available from the later checkpoint, labelled "partial replay".
- D5: URDF-derived models keep Euler, default `kv` 0.2, and reject unstable values (`kv * dt / wheel_inertia` of 1 or more). `implicitfast` is not adopted.
- D6: Telemetry uses `multiprocessing.Queue` and drops the newest message when full (not the oldest). Telemetry gaps do not affect replay.
- D7: Control transport stays `multiprocessing.Queue`. `last_step_received` is the boundary of known evidence. There is no "tail Gap", and loss after the boundary is unknown and never claimed.
- D8: Design wording corrected: "tail Gap" removed, "drop oldest" replaced, queue bounds stated in messages (not rows; K rows per message multiplies the backlog by K), Requirements 13.3 and 27.3 reworded so the real-time promise applies only when the machine can sustain it and the achieved factor is always shown.
- D9: Heartbeat timeout 2 s; verify when the real worker is built.
- D10 (OQ-24): Timed Out is confirmed as the tenth status. A timeout during an open capture finalises that capture as Partial with the actual post-event duration.

## Open questions

- Exact MuJoCo version: awaiting user approval; do not write a version number into any file before then.
- Also open: Measured_Movement, detector defaults, responsiveness numbers (OQ-8), 3D viewer, package import in the MVP, import limits, project removal default, imported initial position, storage paths. See "Open Questions" in `.kiro/specs/navtrace/requirements.md`. Use proposed defaults, keep them configurable and mark them pending.
- Accepted at Checkpoint 4 as configurable placeholders, still marked pending: telemetry 50 Hz, checkpoint interval 1.0 s, rolling buffer safety bound 100 MB, queue bounds in messages (telemetry 500, checkpoint 64, control 4096, status 64, command 16), heartbeat 2 s (verify when the real worker is built), command polling every 10 steps, control batching K=1 in real-time mode with optional K=10 in as-fast mode.

- Pending: texture formats not supported in the MVP; revisit after Run B. `.png`, `.jpg` and `.jpeg` assets are rejected with the reason "Texture images (.png) are not supported in this version." (Decision at Batch 4 Run A follow-up.)
- Include depth is 5 (OQ-13 default, pending). `navtrace/importer/limits.py` is the single source; `navtrace/sim/model_refs.py` reads it.

## Batch 2 known limitations

- Host/Origin check: added in Batch 4 Run B part 2 (`navtrace/app/guard.py`, task 9.14). It is not authentication; any local program can still call the API.
- No test for a failed settings write or for load_settings returning ok=False.
- Default port 8765 is a placeholder.
- Data and export paths are still pending (OQ-11).

## Batch 3 known limitations

- The three examples are first placements. Waypoints, obstacle layout, speed limits, `max_duration_s` and the Detector A, B and C thresholds are untuned and no run has verified them. The Detector_B threshold of 10 N is a placeholder with no measured basis. Tuning happens in task 11.7.
- The incident example has `final_status` set to null until 11.x. The goal is behind the barrier, so the run may end Timed Out.
- Include and asset path resolution (relative to the main model file's directory) is unverified for nested directories.
- The ElementTree pre-check (DOCTYPE and ENTITY rejection) is basic only until Batch 4 adds `defusedxml` and the full import checks.
- The example registry checks required keys and the example id and model file match. It does not validate value ranges.

## Batch 4 Run B part 1 known limitations

- URDF evidence comes only from `tiny_diffdrive.urdf` and small edited variants (two driven wheels about the base y axis). No third-party URDF, xacro output, multi-tree model, other wheel layout, mimic wheel or other axis was tested. Wheel radius and separation are not checked against geometry.
- OBJ and multi-mesh derived models were not compiled. Only one binary STL was used.
- Driving was checked once (a short forward run) plus a 500-step derived-versus-in-memory comparison. No long or contact-heavy runs.
- Body, joint, geometry and actuator limits are checked after compile, so an over-limit model is compiled before it is rejected. File size and count limits bound its size.
- Compile-error wording was checked against about ten MuJoCo message shapes. Other messages get the generic `compile_failed` reason with the raw text as detail.
- An MJCF without wheel actuators gets Passive only through `gate_not_urdf`. Actuators are added to URDF models only.
- `wheel_ctrl` was not ported from the spike. It belongs to task 11.2.
- Basic validation does not make hostile files safe.

## Batch 4 Run B part 2 known limitations

- The import path is typed by the user (full local path). A browser upload is proposed under task 9.14 notes and not built.
- Import sessions (preflight results) are held in memory; a server restart drops them, and `staging/` folders left by a crash are not cleaned up.
- The incident library does not exist yet, so the Welcome screen shows no Incident counts (Requirement 1.4). Removal with "keep" retains `model/` and `derived/` and writes `retained.json`; the Incident store (later batch) must read it. OQ-20 (default "keep") is still pending.
- MJCF wheel confirmation takes control limits from the model's own velocity actuators and requires a `ctrlrange` on them. NAVTRACE never adds or changes actuators in an MJCF model. Evidence is for the tiny fixtures and small variants only.
- The URDF driving check is wheel response only (the fixture has no floor). The browser UI (`projects.js`) is checked by syntax and string tests plus manual browser checks, not by an automated browser test.
- The Host/Origin guard allows a request with no Origin header (curl, tests).
- Plausibility check (wheel radius and separation against the model's geometry): tolerance 25 percent, a placeholder marked pending, configurable (`ProjectManager(plausibility_tolerance=...)`). It is a warning with a second confirmation ("Use my values anyway"), never a rejection, and a passing value is not "verified". Radius is measured only from cylinder, sphere or capsule geoms on the wheel body; otherwise the UI says it could not be measured and does not warn.
- After a URDF wheel setup is saved, the project also offers the Actuator test profile (the model then has actuators). MJCF projects keep the profiles they had.

## Kiroween 2026 scope decision (user, 3 December 2026)

- Submission deadline: 4 December 2026, 2:00 pm Pacific. The full spec cannot be finished by then.
- Approved: build a vertical slice only. Incident example in the worker with the differential-drive profile, simple rolling buffer in the main process, Detector_A only, capture of one incident (checkpoint, controls, telemetry) to JSON and `.npz`, replay in a fresh process with the approved tolerances and the four outcomes, minimal incident page.
- Deferred and listed as planned in the submission: Detectors B and C, incident grouping and recovery, export and package import, full UX polish, most property tests.
- Unchanged: tolerances, three examples, wording rules, no execution of imported files, removed requirements stay removed.
- Browser file and folder upload approved as task 9.17, option A (raw-body PUT per file, no new dependency, one-hour expiry, 200 MiB total). Built in S0 to S3.
- Licence: Apache-2.0 (`LICENSE`). Repository must be public on GitHub with `.kiro/` committed.

## Task 9.17 (browser folder upload) decisions and limitations

- User decisions (3 Dec 2026): option A, per-file raw PUT, no `python-multipart`; one-hour expiry and the Import_Limits totals (200 MiB, 50 MiB per file, 500 files) are accepted as configurable, pending values; it is a separate task inside Batch 4 on branch `batch4c`.
- The browser sends file contents only. The stored project's `original_path` reads "browser upload: <file> (file contents only)" and is display only.
- Only .xml, .urdf, .stl, .obj, .png, .jpg and .jpeg are stored; other files are rejected with a reason. Textures are stored only so the preflight can name them as unsupported.
- Upload sessions are in memory; after a restart their folders are removed on the next upload. There is no cap on the number of concurrent upload sessions (a local program could fill the disk with many sessions; each is bounded by the limits).
- The folder picker uses `webkitdirectory` (Firefox and Chromium-based browsers). It was not tested in an automated browser; the client script is checked by syntax and string tests plus manual checks.
- A not-ready preflight removes the uploaded copy, so the folder must be chosen again after fixing the files.
