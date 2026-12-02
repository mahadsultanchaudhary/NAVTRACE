---
inclusion: always
---

# NAVTRACE Product

NAVTRACE is a local-first MuJoCo simulation monitoring, incident recording, investigation and replay tool. It is a companion developer tool, not a replacement for MuJoCo, a robotics IDE, a ROS 2 debugger or an AI chatbot.

Sources of truth: `NAVTRACE_Product_Brief.txt` and `.kiro/specs/navtrace/` (requirements.md, design.md, tasks.md).

## Users

Robotics developers, simulation engineers and researchers using MuJoCo, mainly for mobile robots.

## Core promise

Watch a running MuJoCo simulation, detect configured abnormal behaviour, automatically preserve evidence from before and after the incident, and let the developer reopen and replay it after the original simulation process has ended.

## Primary workflow

1. Open a built-in example or import a supported model (files are copied into NAVTRACE-managed storage; originals are never touched).
2. Validate, inspect and configure the model.
3. Run and monitor telemetry.
4. A detector triggers; evidence from before and after is preserved.
5. Inspect the incident, replay it from a saved checkpoint, compare with the record.
6. Export a portable incident package.

## Examples (exactly three)

- Nominal: completes, no incident.
- Robust: hard environment, collision detection on, minor contact below the Detector_B threshold allowed, significant obstacles genuinely avoided by hand-placed waypoints (no obstacle sensing or planning), no incident.
- Incident: blocked corridor, Detector_A (Critical) triggers, replayable incident saved.

## Behaviour rules

- Control profiles only: differential drive, actuator test, passive. No external controllers.
- Ten statuses: Ready, Validating, Compiling, Running, Paused, Capturing incident, Completed, Timed Out, Failed, Terminated. Timed Out is a tenth status, confirmed at Checkpoint 4 (OQ-24).
- Completion: differential drive completes at the final waypoint within Goal_Tolerance (0.15 m) held for Dwell_Period (1.0 s). If its time or step limit comes first, a Timeout_Event (Warning) is raised and the run ends Timed Out, which is neither Completed nor Failed. Actuator test and passive finish at the configured duration or steps, never raise Timeout_Event, never end Timed Out and are never navigation failures.
- Severity: Info and Warning go to the event log (capture optional per detector); Critical captures an incident. Timeout is Warning; runtime error is Critical. Critical incidents captured during a Timed Out run are kept unchanged.
- Grouping: during an active capture window, every capture-enabled trigger joins the one incident as ordered trigger records. After the window, a Genuinely_Different_Detector (identity differs from every contributor) opens a new incident even while a contributor is still recovering. A contributor needs Recovery (cleared for Recovery_Hold, default 2.0 s, no window active) before it can open a new incident; a re-trigger earlier writes a log entry only.
- Replay outcomes (exactly four): Matched, Different, "Environment differs — comparison only", Replay unavailable. Matched and Different only when MuJoCo version, OS and CPU architecture equal the incident record; a differing environment never claims verification. Replay is tolerance-checked reproduction (position 1e-6 m, angles 1e-6 rad with wrapped yaw, velocities 1e-5, time 1e-9 s).
- Restart resets to original initial conditions and controller state, saves any in-progress capture as Partial (reason "Restart"), closes the old run as Terminated and starts a new run with a new run id. It is separate from replay and never restores an incident checkpoint.

## Boundaries

- Imported files get basic validation only; warn users to import from trusted sources. Never execute imported scripts, binaries, shared libraries or plugins.
- Detectors report observed conditions, not root causes.

## Out of scope for MVP

ROS 2, Nav2, Gazebo, physical robots, fleets, cloud services or accounts, LLM features, external controller execution, plugins, MJZ import, Monte Carlo, large-scale RL, bit-identical cross-platform replay, Podman, container hardening, pip-audit, Trivy, GitHub Actions, databases.
