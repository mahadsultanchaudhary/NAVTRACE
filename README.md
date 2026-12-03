# NAVTRACE

NAVTRACE is a local-first tool for watching a MuJoCo simulation, saving evidence when a detector triggers, and replaying that evidence later in a fresh process. It is a companion tool for robotics developers and is not a replacement for MuJoCo or a debugger.

**Status: Kiroween 2026 submission build.** The central path works end to end. The full design in `.kiro/specs/navtrace/` is larger and is not finished (see "What is not built").

## What it does

1. Runs a built-in MuJoCo example in a separate worker process, using a built-in differential-drive control profile.
2. Streams telemetry, physics checkpoints and every control input to the main process, which keeps a rolling buffer (like a dashcam).
3. Detector_A ("Possible robot stall") watches for commanded motion with no measured motion. Measured speed is the mean over the last 0.3 s (`smoothing_s`), so contact jitter does not reset the stall timer. When it triggers at Critical severity, NAVTRACE saves one incident: a description (JSON), the numbers (NumPy `.npz`), a physics checkpoint from before the event, every control row, and a copy of the model files with hashes.
4. After the original process has ended, you can replay the incident. A new process compiles the stored model, restores the checkpoint, steps the recorded controls and compares the result with the record.

Replay is **tolerance-checked reproduction** (position 1e-6 m, angles 1e-6 rad with wrapped yaw, velocities 1e-5, time 1e-9 s). The result is one of: Matched, Different, "Environment differs — comparison only", or Replay unavailable. Matched or Different is reported only when the MuJoCo version, operating system and CPU architecture equal the record. NAVTRACE does not claim bit-identical replay across versions, CPUs or operating systems.

A detector reports an observed condition. It does not determine a cause.

The **Settings** page shows the data folder, port, MuJoCo version, operating system, CPU, replay tolerances, Detector_A thresholds (placeholders), import limits and queue bounds. The Live Monitor draws the robot as a top-down shape with a heading arrow. The shape is sized for the example robot (0.30 m by 0.20 m). For an imported project it is a schematic marker, not to scale.

If the worker dies, the incident is saved from the evidence already received, marked Partial, and it still replays up to the last step received.

You can also import your own model (MJCF `.xml` or URDF `.urdf`, binary STL or OBJ meshes) by choosing a folder or files in the browser. NAVTRACE copies the accepted files into its own storage and never changes your originals. Import checks are basic validation only. They do not make a hostile file safe, so import models only from sources you trust. Imported files are never executed.

Running an imported project is supported for a small subset only: an MJCF model with its own velocity actuators on two wheel joints, or a URDF with two driven wheels about the base y axis (NAVTRACE adds the actuators to a derived copy after you confirm the joints). The base body needs a free joint. On the Project page, "Run options" takes waypoints (x, y), maximum linear and angular speed and a maximum duration; the initial heading is 0 and defaults come from your saved wheel setup. The run uses the managed copy, the differential-drive profile and the incident example's Detector_A thresholds. The controller has no obstacle sensing and no path planning. A model without a floor, or one whose base falls more than 1 m, ends Failed with a readable message. Incident capture stores the managed model files and meshes with hashes so replay compiles the same model in a fresh process, as a tolerance-checked reproduction. This was checked with the tiny test fixtures and small variants only. NAVTRACE does not claim that arbitrary MJCF or URDF models run.

## Install and run

Needs Python 3.12 and a Linux machine (developed on Linux Mint).

```
python3 -m venv .venv
.venv/bin/python -m pip install --no-cache-dir -r requirements-batch4.lock.txt
.venv/bin/python -m navtrace
```

Open http://127.0.0.1:8765 in a browser. The service listens on 127.0.0.1 only and has no login.

## Try it (about two minutes)

1. Open **Simulation Lab**. Choose "Blocked corridor incident" and speed "5x". Click **Start**.
2. In **Live Monitor** the robot drives toward a barrier and stops. The incident is triggered a couple of seconds after the stop, once Detector_A has seen commanded motion with no measured motion for its hold time. The event log shows it.
3. When the run ends (Timed Out, because the goal is behind the barrier), open **Incidents** and click the incident.
4. Click **Replay from saved checkpoint**. A new process replays it. The result table shows each signal's difference and tolerance.
5. Optional: import a model in **Projects**. If it is in the supported subset described above, fill in **Run options** on its Project page and start a run. Other models can be imported and validated but not run. Basic validation does not make hostile files safe. The server process compiles an imported model itself before the worker starts, so a model that crashes the MuJoCo compiler can stop the server.

The "Nominal navigation" and "Robust navigation" examples finish without an incident, and their robots have no obstacle contact in the runs checked.

## Tests

```
.venv/bin/python -m pytest -q            # all tests
.venv/bin/python -m pytest -q -m slow    # slow tests
```

Tests write only inside the project (`.tmp/pytest`) and never touch your real data directory.

## What is not built

Planned in the spec but not in this build: Detectors B (contact) and C (instability), incident grouping and recovery rules, portable incident export and package import, running imported models beyond the subset above (the Run options form covers that subset only), a full incident library, and most property tests. Waypoints and detector thresholds for the examples are placeholders that have been checked only by the runs above.

## Limits

- Evidence comes from one machine and tiny models. No cross-platform or general-model claim is made.
- URDF wheel setup was checked on one fixture and small variants (two driven wheels about the base y axis).
- The Host/Origin check is not authentication; any local program can call the API.

## Built with Kiro

The project was built with Kiro using spec-driven development, steering files and a hook. See `.kiro/specs/navtrace/` (requirements, design, tasks), `.kiro/steering/` (product, technology, conventions and fixed decisions) and `.kiro/hooks/`.

## License

Apache License 2.0. See `LICENSE`.
