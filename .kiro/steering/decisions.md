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

## Open questions

- OQ-24: tenth status "Timed Out" (deviation from the brief's nine). Kept pending confirmation.
- Exact MuJoCo version: awaiting user approval; do not write a version number into any file before then.
- Also open: URDF fallback, mesh and `package://` rules, Measured_Movement, detector defaults, checkpoint interval, telemetry rate, buffer and queue bounds, responsiveness numbers, 3D viewer, package import in the MVP, import limits, project removal default, imported initial position, storage paths. See "Open Questions" in `.kiro/specs/navtrace/requirements.md`. Use proposed defaults, keep them configurable and mark them pending.
