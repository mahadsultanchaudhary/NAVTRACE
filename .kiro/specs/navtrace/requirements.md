# Requirements Document

## Release scope

**v0.1 implements a vertical slice of this document.** Built and tested: built-in and imported-model runs with the differential-drive profile, a worker process, a rolling buffer in the main process, Detector_A, incident capture to JSON and `.npz`, replay in a fresh process with the four comparison outcomes and the approved tolerances (tolerance-checked reproduction), import preflight with basic validation, browser upload, and the Projects, Simulation Lab, Live Monitor, Incidents and System Info pages.

Planned, not built in v0.1: Detectors B and C, incident grouping and recovery, portable export and package import, the full property-test suite (only Properties 3 and 4 have property tests), and a heartbeat for hung workers. Sections below marked "Status: planned, not built" or "Status: partly built" say which parts are unbuilt. Requirement numbers are unchanged. See `tasks.md` for the per-task state.

## Introduction

NAVTRACE is a local-first companion tool for developers who use MuJoCo, mainly for mobile robot development. NAVTRACE runs a MuJoCo simulation, watches it with configurable detectors, keeps a bounded rolling history of telemetry, physics state and control inputs, and automatically preserves evidence from before and after a detected abnormal condition. The developer can reopen a saved incident after the original simulation process has ended, restore the saved MuJoCo physics state, replay the recorded controls, compare the replay with the original record, and export a portable incident package.

NAVTRACE supports two starting paths: three built-in example simulations that work without any import, and import of the developer's own supported MuJoCo model (MJCF or URDF with STL/OBJ meshes). NAVTRACE drives models only with its own trusted built-in control profiles. It does not execute imported scripts, binaries, plugins or controller code.

NAVTRACE is not a replacement for MuJoCo, not a robotics IDE, not a ROS 2 debugging platform and not an AI assistant. Detectors report observed conditions, not root causes. Import validation is basic validation for trusted projects and is not a sandbox. Replay is checked against documented tolerances and is not promised to be bit-identical across MuJoCo versions, CPU architectures or numerical environments.

Architecture (approved by the user on 1 December 2026): a local FastAPI service bound to 127.0.0.1 serves a lightweight HTML/CSS/JavaScript user interface. MuJoCo stepping runs in a separate Simulation_Worker process. The recorder and the detectors run in the Main_Process, which holds the Rolling_Buffer so that evidence survives a crash of the Simulation_Worker. Incident metadata is stored as JSON and numerical recordings as NumPy arrays. Models and assets are identified by SHA-256 hashes. The 2D top-down trajectory is the MVP visual; an optional 3D viewer is never required by the recorder.

Source of truth: `NAVTRACE_Product_Brief.txt` (version 1.0, 1 December 2026), amended by the user decisions of 1 December 2026 recorded in this document. Items the brief leaves ambiguous are listed in the "Open Questions Requiring User Approval" section. Entries marked RESOLVED record a user decision. Entries marked OPEN keep a proposal that is not approved and must be confirmed before design is finalised.

## Glossary

- **NAVTRACE**: The complete local application described by this document.
- **Welcome_Screen**: The first screen shown on launch, offering import, built-in examples, recent projects and an incident library summary.
- **Built_In_Example**: One of the three simulations shipped with NAVTRACE (Nominal_Example, Robust_Example, Incident_Example), each with robot model, environment, control profile, configuration and expected outcome.
- **Nominal_Example**: The built-in differential-drive robot following a route through a clear indoor environment with ordinary obstacles.
- **Robust_Example**: The built-in differential-drive robot navigating narrow passages, obstacles and tight turns with collision detection active.
- **Incident_Example**: The built-in differential-drive robot commanded forward into a blocked corridor.
- **Project**: A NAVTRACE record that references a model source (Built_In_Example or imported files), its configuration, its import status and its incidents.
- **Project_Manager**: The NAVTRACE component that creates, lists, reopens and removes Projects.
- **Original_Files**: Files on the developer's disk that the developer selected for import.
- **Importer**: The NAVTRACE component that discovers, validates and compiles an imported model and its assets.
- **Project_Directory**: The asset directory the developer selects during import; the root within which all referenced asset paths must resolve.
- **Supported_Model_File**: A file with extension `.xml` (MJCF) or `.urdf`.
- **Supported_Mesh_File**: A mesh file in STL or OBJ format that the chosen MuJoCo version can load.
- **Forbidden_Content**: Python or shell scripts, executable binaries, shared libraries (`.so`, `.dll`, `.dylib`), MuJoCo plugin declarations, MJZ archives, DTD declarations, XML external entity declarations, and asset formats outside the supported set.
- **Import_Limits**: The configured maximum file size, file count, include depth, mesh count and model complexity accepted by the Importer.
- **Preflight_Report**: The report the Importer produces after validating an import.
- **Model_Inspector**: The NAVTRACE component that lists candidate bodies, joints, actuators, sensors and wheel joints of a compiled model.
- **Control_Profile**: A NAVTRACE-supplied method of driving a model. The three profiles are Differential_Drive_Profile, Actuator_Test_Profile and Passive_Profile.
- **Differential_Drive_Profile**: A Control_Profile that maps left and right wheel actuators, uses wheel radius and wheel separation, and drives the robot toward configured waypoints with the Waypoint_Follower.
- **Waypoint_Follower**: The basic waypoint-following controller included with NAVTRACE.
- **Actuator_Test_Profile**: A Control_Profile that applies configured actuator commands clamped to configured bounds.
- **Passive_Profile**: A Control_Profile that applies zero or no control and only observes the model.
- **Simulation_Lab**: The NAVTRACE area where a run is configured and controlled.
- **Run_Configuration**: The settings for one run: Project, maximum duration or step count, execution mode (real-time or as-fast-as-possible), initial robot position where supported, enabled detector profile, Pre_Event_Window, Post_Event_Window, and whether a Critical incident stops the simulation.
- **Simulation_Worker**: The process that executes MuJoCo stepping for a run, separate from the user interface.
- **Run**: One execution of a Project under a Run_Configuration.
- **Simulation_Status**: One of ten values: Ready, Validating, Compiling, Running, Paused, Capturing incident, Completed, Timed Out, Failed, Terminated. DEVIATION FROM THE PRODUCT BRIEF: the brief lists nine statuses; "Timed Out" is a tenth, introduced by the user's wording on 1 December 2026 and confirmed at Checkpoint 4 (OQ-24, resolved).
- **Timed_Out**: The Simulation_Status of a Differential_Drive_Profile Run that reached its configured maximum duration or step count before the goal completion condition of Requirement 34 was met. Timed_Out is neither Completed nor Failed.
- **Live_Monitor**: The NAVTRACE area that shows telemetry, visualisation, detector status and run controls during a Run.
- **Telemetry_Signal**: One of the bounded set of recorded signals: robot position, linear velocity, angular velocity, control commands, joint positions, joint velocities, selected contact measurements, simulation time and simulation step.
- **Measured_Movement**: The robot base speed derived from simulation data and used by Detector_A (definition for imported models is an open question).
- **Detector**: A configurable rule that evaluates Telemetry_Signals and reports an observed condition. Detectors are Detector_A, Detector_B, Detector_C, Timeout_Event and Runtime_Error_Event.
- **Detector_A**: Command-motion mismatch detector, reporting "Possible robot stall".
- **Detector_B**: Excessive contact detector, reporting "Excessive contact detected".
- **Detector_C**: Motion instability detector, reporting "Motion instability detected".
- **Timeout_Event**: The event raised, at Severity Warning, when a Differential_Drive_Profile Run reaches its configured maximum duration or step count before completing its goal. The Run then ends with Simulation_Status Timed_Out.
- **Runtime_Error_Event**: The event raised when MuJoCo reports a runtime error or the Simulation_Worker terminates unexpectedly.
- **Severity**: One of Info (unusual behaviour worth observing), Warning (possible problem) or Critical (condition warrants preserving evidence and may stop the simulation).
- **Flight_Recorder**: The NAVTRACE component that maintains the Rolling_Buffer and assembles Incidents.
- **Rolling_Buffer**: A bounded in-memory history, held in the Main_Process, of Telemetry_Signals, Checkpoints and control inputs covering at least the Pre_Event_Window and extending back to the Replay_Start_Checkpoint.
- **Pre_Event_Window**: The configured duration of history preserved before a trigger; default 20 seconds of simulation time.
- **Post_Event_Window**: The configured duration recorded after a trigger; default 10 seconds of simulation time.
- **Simulation_State**: The full integration state of the MuJoCo simulation retrieved through the official MuJoCo state API (for example `mj_getState` with the integration state specification), sufficient to restore the simulation with `mj_setState`.
- **Checkpoint**: A Simulation_State captured at a known Step_Index, together with the simulation time of that step.
- **Step_Index**: The integer count of MuJoCo physics steps since the start of a Run. State k is the state after k steps. Control row k is the control applied at state k and produces state k+1. Approved by the user on 1 December 2026 after Batch_1A review.
- **Control_History**: The time-ordered sequence of control inputs (`ctrl` values and any other applied inputs) with simulation step indices. Row k holds the control applied at state k (the state after k steps), which produces state k+1.
- **Incident**: The saved evidence record produced when a capture-enabled Detector triggers or an error event occurs. One Incident can hold several Trigger_Records.
- **Trigger_Record**: The record of one Detector trigger or error event inside an Incident (Detector identity, threshold, duration, Severity, trigger simulation time, trigger Step_Index).
- **Capture_Status**: One of Complete, Partial or Failed, describing how much of the intended Incident evidence was saved.
- **Replay_Availability**: An Incident attribute that is "Available" only when the model, approved assets, Simulation_State and Control_History required for replay are present and hash-verified, and is "Unavailable" otherwise.
- **Incident_Store**: The local on-disk storage of Incidents.
- **Incident_Library**: The NAVTRACE area listing saved Incidents.
- **Incident_Detail_View**: The NAVTRACE area presenting one Incident.
- **Replay_Engine**: The NAVTRACE component that recompiles the incident model, restores Simulation_State and applies Control_History.
- **Replay_Comparator**: The NAVTRACE component that compares a replay with the original record.
- **Replay_Tolerances**: The documented numeric tolerances used by the Replay_Comparator for each compared measurement. Approved by the user on 1 December 2026 after Batch_1A review: position 1e-6 m; joint angle 1e-6 rad; yaw 1e-6 rad, using the wrapped angular difference; linear velocity and angular velocity 1e-5 in their respective units (m/s and rad/s); simulation time 1e-9 s. **Replay_Tolerance** (singular) is the tolerance of one compared measurement.
- **Same_Environment**: The condition in which the replay MuJoCo version, operating system and CPU architecture all equal the values recorded in the Incident.
- **Comparison_Result**: One of four outcomes: Matched, Different, "Environment differs — comparison only" (with an em dash) or Replay unavailable. Matched and Different are produced only in a Same_Environment. "Environment differs — comparison only" is produced when the MuJoCo version, operating system or CPU architecture differs from the Incident record, and it does not claim replay verification.
- **Incident_Package**: A portable export of one Incident.
- **Exporter**: The NAVTRACE component that writes Incident_Packages.
- **Package_Importer**: The NAVTRACE component that opens an Incident_Package for inspection and replay.
- **Package_Format_Version**: The version identifier of the Incident_Package layout.
- **Model_Hash**: A cryptographic hash (SHA-256) of the main model file; **Asset_Hash** is the same for each asset file.
- **Reference_Machine**: Linux Mint, Intel Core i5 7th generation, 8 GB RAM, SSD.
- **Main_Process**: The NAVTRACE process that hosts the Local_Service, the Flight_Recorder, the Detectors, the Incident_Store access and the Rolling_Buffer.
- **Local_Service**: The FastAPI HTTP service of the Main_Process, bound to the loopback address 127.0.0.1.
- **Web_UI**: The lightweight HTML, CSS and JavaScript user interface served by the Local_Service.
- **Worker_Message**: A message sent from the Simulation_Worker to the Main_Process. Message types are Telemetry_Message, Checkpoint_Message, Control_Input_Message, Run_Status_Message and Worker_Exit_Message.
- **Sequence_Number**: A per-message-type integer that increases by exactly 1 for each Worker_Message of that type, starting at 0 for each Run.
- **Gap**: A missing Sequence_Number or a missing Step_Index in a stream of Worker_Messages detected by the Main_Process.
- **Message_Queue_Bound**: The maximum number of Worker_Messages held in a queue between the Simulation_Worker and the Main_Process.
- **Replay_Start_Checkpoint**: The latest Checkpoint whose simulation time is at or before the start of the nominal Pre_Event_Window; if the Run has no such Checkpoint, the Checkpoint of the initial state at Step_Index 0.
- **Retained_Window**: The evidence interval that starts at the Replay_Start_Checkpoint and ends at the end of the post-event evidence.
- **Replay_Process**: A fresh operating-system process, started for one replay, that has not previously stepped the simulation being replayed.
- **Restart**: The Simulation_Lab action that resets the simulation to the original initial conditions of the Run_Configuration and resets the state of the active Control_Profile. Restart is separate from incident replay.
- **Recovery**: The condition in which a Detector's trigger condition has stayed cleared for the Recovery_Hold and no capture window for an Incident is active.
- **Contributor_Detector**: A Detector that added at least one Trigger_Record to a given Incident.
- **Genuinely_Different_Detector**: With respect to a given Incident, a Detector whose detector identity (Detector_A, Detector_B, Detector_C, Timeout_Event or Runtime_Error_Event) differs from the detector identity of every Contributor_Detector of that Incident.
- **Recovery_Hold**: The configurable duration of simulation time for which a Detector condition must stay cleared before Recovery; default 2.0 seconds.
- **Goal_Tolerance**: The configurable radial distance in metres within which the robot base must stay of the final waypoint; default 0.15 m.
- **Dwell_Period**: The configurable duration of simulation time for which the robot base must stay within the Goal_Tolerance of the final waypoint; default 1.0 second.
- **MjSpec**: The official MuJoCo model-editing specification API used to modify a model in memory.
- **Batch_1A**: The essential replay feasibility prototype defined in Requirement 36.
- **Batch_1B**: The set of separate feasibility investigations defined in Requirement 36.
- **Approved_Dependencies**: The third-party packages approved for NAVTRACE: mujoco, numpy, fastapi, uvicorn, defusedxml, pytest and httpx (test-only). Hypothesis and Plotly.js are optional.

## Out of Scope for the MVP

The following are excluded from this release and SHALL NOT be reintroduced without an explicit decision by the user:

- ROS 2, Nav2 and physical robot support
- Gazebo integration
- Fleet monitoring and multi-robot orchestration
- Cloud services, user accounts, remote dashboards and hosted execution
- LLM-based root-cause diagnosis or code fixes, and any LLM dependency in recording or replay
- Execution of arbitrary Python, shell or native controller code, and any user plugin system
- MJZ archive import
- General-purpose Monte Carlo experiment orchestration
- Large-scale reinforcement learning
- Guaranteed bit-identical replay across platforms
- Rootless Podman, strict container or security hardening work, pip-audit, Trivy and GitHub Actions
- A database, unless a later demonstrated requirement justifies one
- Any third-party dependency outside the Approved_Dependencies without an explicit decision by the user

## Requirements

### Requirement 1: Welcome Screen and First Launch

**User Story:** As a robotics developer, I want NAVTRACE to be useful on first launch without importing anything, so that I can see the recorder and replay workflow immediately.

#### Acceptance Criteria

1. WHEN NAVTRACE launches, THE Welcome_Screen SHALL display an "Import your simulation" action, an "Explore built-in examples" action, a recent projects list and an incident library summary.
2. WHEN NAVTRACE launches with no existing Projects, THE Welcome_Screen SHALL offer all three Built_In_Examples for selection.
3. WHEN the developer selects a Built_In_Example on the Welcome_Screen, THE Project_Manager SHALL create a Project from that Built_In_Example without requiring any file import.
4. THE Welcome_Screen SHALL show, in the incident library summary, the total number of saved Incidents and the number of Incidents per Severity.
5. THE NAVTRACE SHALL provide the main areas Projects, Simulation Lab, Live Monitor, Incidents and System Info.

### Requirement 2: Nominal Navigation Example

**User Story:** As a developer evaluating NAVTRACE, I want a healthy-operation example, so that I can confirm the recorder does not create false incidents during normal behaviour.

#### Acceptance Criteria

1. THE Nominal_Example SHALL include a differential-drive robot model, a clear indoor environment with ordinary obstacles, a configured Differential_Drive_Profile with route waypoints, a Run_Configuration and a documented expected outcome.
2. WHEN the Nominal_Example runs with its default Run_Configuration, THE Waypoint_Follower SHALL drive the robot to the final waypoint within the configured maximum duration.
3. WHEN the Nominal_Example runs with its default Run_Configuration, THE Simulation_Lab SHALL end the Run with Simulation_Status Completed and zero Incidents.
4. WHEN the Nominal_Example Run ends, THE Live_Monitor SHALL make the recorded Telemetry_Signals for the Run available for inspection.

### Requirement 3: Robust Navigation Example

**User Story:** As a developer evaluating NAVTRACE, I want an example in a difficult environment that succeeds, so that I can confirm a challenging environment is not automatically treated as a failure.

#### Acceptance Criteria

1. THE Robust_Example SHALL include a differential-drive robot model, an environment with narrow passages, obstacles and tight turns, a configured Differential_Drive_Profile, a Run_Configuration and a documented expected outcome.
2. WHILE the Robust_Example runs, THE NAVTRACE SHALL keep MuJoCo collision detection enabled between the robot and every obstacle geometry in the environment.
3. WHEN the Robust_Example runs with its default Run_Configuration, THE Waypoint_Follower SHALL drive the robot to the final waypoint within the configured maximum duration.
4. WHEN the Robust_Example runs with its default Run_Configuration, THE Simulation_Lab SHALL end the Run with Simulation_Status Completed, zero Incidents and no Detector trigger at Critical Severity.
5. WHEN the Robust_Example runs with its default Run_Configuration, THE NAVTRACE SHALL record a peak robot-to-obstacle contact force below the Detector_B threshold configured for the Robust_Example for the entire Run, so that minor contact is permitted and no Incident is created.
6. THE Robust_Example SHALL achieve avoidance of significant obstacles through hand-placed waypoints stored in its Control_Profile configuration, and SHALL keep collision detection enabled as stated in criterion 2.
7. THE Waypoint_Follower SHALL use no obstacle sensing, obstacle map or path planning in the Robust_Example, and SHALL follow only the configured waypoints.
8. WHEN the Robust_Example runs with its default Run_Configuration, THE robot SHALL navigate the narrow passages and obstacles without a robot-to-obstacle contact force at or above the Detector_B threshold, so that significant obstacles are avoided and not pushed or passed through.

### Requirement 4: Incident Scenario Example

**User Story:** As a developer evaluating NAVTRACE, I want a deliberate failure example, so that I can see automatic detection, incident capture and replay end to end.

#### Acceptance Criteria

1. THE Incident_Example SHALL include a differential-drive robot model, an environment containing a blocked corridor, a configured Differential_Drive_Profile that commands the robot forward into the blockage, a Run_Configuration with Detector_A enabled at Critical Severity and a documented expected outcome.
2. WHEN the Incident_Example runs with its default Run_Configuration, THE Detector_A SHALL trigger while the robot is in contact with the blockage.
3. WHEN Detector_A triggers during the Incident_Example, THE Flight_Recorder SHALL save an Incident containing pre-event and post-event evidence with Capture_Status Complete and Replay_Availability Available.
4. WHEN the Incident_Example Incident is saved, THE Incident_Library SHALL list the Incident.
5. WHEN the developer opens the Incident_Example Incident, THE Replay_Engine SHALL replay the Incident according to Requirements 21 and 22.

### Requirement 5: Example Repeatability

**User Story:** As a developer, I want built-in examples to behave the same every time, so that their outcomes are trustworthy demonstrations.

#### Acceptance Criteria

1. THE Built_In_Example SHALL use either no random inputs or random inputs generated from a fixed seed stored in the Built_In_Example configuration.
2. WHEN a Built_In_Example is run twice on the same machine with the same Run_Configuration, THE NAVTRACE SHALL produce the same Incident count, the same triggering Detectors and robot trajectories that agree within Replay_Tolerances.

### Requirement 6: Project Management

**User Story:** As a developer, I want to create, reopen and remove projects, so that I can organise my simulations without risking my own files.

#### Acceptance Criteria

1. WHEN the developer chooses a Built_In_Example, THE Project_Manager SHALL create a Project referencing that Built_In_Example.
2. WHEN the developer completes an import with a Preflight_Report result of ready to simulate, THE Project_Manager SHALL create a Project referencing the imported model.
3. WHEN the developer reopens an existing Project, THE Project_Manager SHALL load the Project configuration, import status and associated Incidents saved in the previous session.
4. THE Project_Manager SHALL display for each Project the project name, model identity (model name and Model_Hash), import status and supported features (available Control_Profiles and Detectors).
5. WHEN the developer removes a Project, THE Project_Manager SHALL delete the NAVTRACE Project record and leave every Original_File unchanged on disk.
6. WHEN the developer requests removal of a Project that has saved Incidents, THE Project_Manager SHALL ask the developer to choose between keeping and deleting those Incidents before removal.

### Requirement 7: Model and Asset File Acceptance

**User Story:** As a developer, I want NAVTRACE to accept my supported MuJoCo model files and reject unsupported or dangerous content, so that only a documented subset of models enters the tool.

#### Acceptance Criteria

1. WHEN the developer starts an import, THE Importer SHALL ask the developer to select one main Supported_Model_File and one Project_Directory.
2. WHEN a main model file with extension `.xml` is selected, THE Importer SHALL treat the file as MJCF.
3. WHEN a main model file with extension `.urdf` is selected, THE Importer SHALL treat the file as URDF.
4. WHEN the Importer discovers assets, THE Importer SHALL list every file referenced by the main model file and its includes.
5. WHEN a referenced asset is a Supported_Mesh_File, THE Importer SHALL mark the asset as accepted.
6. IF a selected or referenced file is a Python script, shell script, executable binary or shared library (`.so`, `.dll`, `.dylib`), THEN THE Importer SHALL reject the file and record the reason in the Preflight_Report.
7. IF the main model file or an included file contains a MuJoCo plugin declaration, THEN THE Importer SHALL reject the import and record the reason in the Preflight_Report.
8. IF the selected main model file is an MJZ archive, THEN THE Importer SHALL reject the file and state that MJZ archives are not supported in this version.
9. IF a referenced asset has a format outside the supported set, THEN THE Importer SHALL reject the asset and record the format and reason in the Preflight_Report.
10. THE Importer SHALL execute no imported script, binary, shared library or plugin at any stage of import, validation, simulation, replay or export.
11. THE Importer SHALL accept as Supported_Mesh_File only binary STL files and OBJ files (Checkpoint 4 decision D2, OQ-2).
12. IF a referenced mesh is an ASCII STL file, THEN THE Importer SHALL reject it with a NAVTRACE message stating that only binary STL is supported, and SHALL NOT show only the raw MuJoCo error.
13. THE Importer SHALL run its own mesh preflight before compilation, because MuJoCo does not: path confinement for absolute paths, parent traversal, `meshdir` escapes, escaping symlinks and `<include>` outside the Project_Directory; extension against content (a binary STL file size equals 84 plus 50 times the face count, and an OBJ file is text); and file size and mesh count against the Import_Limits.
14. THE Importer SHALL reject every `package://` mesh URI in the MVP (option P1), and SHALL reject `file://` and `http://` URIs, recording the reason in the Preflight_Report. Rewriting `package://` paths into the Project_Directory (options P2 and P3) is not part of the MVP.

### Requirement 8: Path Confinement and XML Safety Checks

**User Story:** As a developer, I want asset references confined to my selected project directory and unsafe XML rejected before compilation, so that an import cannot read files outside the project I chose.

#### Acceptance Criteria

1. WHEN the Importer resolves a relative asset path, THE Importer SHALL accept the path only if the fully resolved path lies within the Project_Directory.
2. IF an asset reference is an absolute path, THEN THE Importer SHALL reject the reference and record the path in the Preflight_Report.
3. IF an asset reference resolves outside the Project_Directory through parent-directory traversal, THEN THE Importer SHALL reject the reference and record the path in the Preflight_Report.
4. IF an asset reference is a symbolic link whose target resolves outside the Project_Directory, THEN THE Importer SHALL reject the reference and record the link and target in the Preflight_Report.
5. IF the main model file or an included file contains a DTD declaration or an XML external entity declaration, THEN THE Importer SHALL reject the import before MuJoCo compilation starts and record the reason in the Preflight_Report.
6. IF an import exceeds any Import_Limit (file size, file count, include depth, mesh count or model complexity), THEN THE Importer SHALL reject the import and report which limit was exceeded, the limit value and the measured value.

### Requirement 9: Model Compilation and Validation

**User Story:** As a developer, I want my model compiled and validated before simulation, so that I see clear problems before a run starts.

#### Acceptance Criteria

1. WHEN all file, path and XML checks pass, THE Importer SHALL compile the model with MuJoCo before any simulation of the model is allowed.
2. WHILE a Project's model has not compiled successfully, THE Simulation_Lab SHALL keep the Start control disabled for that Project.
3. IF MuJoCo compilation fails, THEN THE Importer SHALL show a human-readable explanation naming the file, the element or line where MuJoCo reports it, and a suggested next step, with the raw MuJoCo message available as secondary detail.
4. IF the Importer encounters an internal error, THEN THE Importer SHALL show a human-readable summary and keep any stack trace in secondary detail.

### Requirement 10: Import Preflight Report

**User Story:** As a developer, I want a preflight report for every import, so that I know exactly what was accepted, what was rejected and whether the model can run.

#### Acceptance Criteria

1. WHEN an import validation finishes, THE Importer SHALL produce a Preflight_Report.
2. THE Preflight_Report SHALL contain the parse and compile result, model name, and counts of bodies, joints, actuators, sensors and geometries.
3. THE Preflight_Report SHALL contain the accepted mesh count, missing assets, unsupported assets, invalid paths and forbidden declarations.
4. THE Preflight_Report SHALL contain the unsupported model features detected and the status of each Import_Limit.
5. THE Preflight_Report SHALL state whether the model is ready to simulate.
6. WHEN the Preflight_Report is displayed, THE Importer SHALL display a warning that models should be imported only from trusted sources and that NAVTRACE validation is basic validation and does not make a hostile file safe.
7. THE NAVTRACE SHALL describe imported models in all user-facing text and documentation without using the terms "sandboxed", "isolated" or "secure" for import validation.

### Requirement 11: Model Inspection for Control Setup

**User Story:** As a developer, I want NAVTRACE to identify likely bodies, joints, actuators, sensors and wheel joints, so that I can set up control without NAVTRACE assuming my model is a mobile robot.

#### Acceptance Criteria

1. WHEN a model compiles successfully, THE Model_Inspector SHALL list the model's bodies, joints, actuators and sensors by name and type.
2. WHEN a model compiles successfully, THE Model_Inspector SHALL list candidate wheel joints, identified as hinge joints with an attached actuator, and mark each as a candidate requiring developer confirmation.
3. IF the Model_Inspector finds no candidate wheel joint pair, THEN THE Model_Inspector SHALL report that the Differential_Drive_Profile is not available for the model and offer the Actuator_Test_Profile and Passive_Profile.
4. THE Model_Inspector SHALL require explicit developer confirmation before a model is configured with the Differential_Drive_Profile.

### Requirement 12: Control Profiles

**Status: partly built.** Only the Differential_Drive profile runs. Actuator_Test and Passive profiles are planned, not built in v0.1.

**User Story:** As a developer, I want trusted built-in control profiles, so that I can drive or observe my imported model without supplying my own controller code.

#### Acceptance Criteria

1. WHERE the Differential_Drive_Profile is selected, THE NAVTRACE SHALL require the developer to map one left wheel actuator and one right wheel actuator.
2. WHERE the Differential_Drive_Profile is selected, THE NAVTRACE SHALL require a positive wheel radius in metres, a positive wheel separation in metres, at least one target waypoint, a positive maximum linear speed in metres per second and a positive maximum angular speed in radians per second.
3. WHERE the Differential_Drive_Profile is selected, THE Waypoint_Follower SHALL command wheel actuators so that the commanded linear speed and angular speed stay within the configured maximums.
4. WHERE the Actuator_Test_Profile is selected, THE NAVTRACE SHALL clamp each applied actuator command to the configured bound and to the actuator's control range defined in the model.
5. WHERE the Passive_Profile is selected, THE NAVTRACE SHALL step the model with no control input applied beyond values defined in the model.
6. IF a Control_Profile configuration value is missing or outside its valid range, THEN THE NAVTRACE SHALL keep the Start control disabled and name the invalid field.
7. THE NAVTRACE SHALL drive models only through the Differential_Drive_Profile, Actuator_Test_Profile and Passive_Profile, and SHALL provide no mechanism to load or execute an external controller.

### Requirement 13: Simulation Lab Configuration and Controls

**User Story:** As a developer, I want to configure and control a run, so that I can choose duration, speed, detectors and recording behaviour.

#### Acceptance Criteria

1. THE Simulation_Lab SHALL let the developer set every field of the Run_Configuration before starting a Run.
2. THE Simulation_Lab SHALL pre-fill the Run_Configuration with documented defaults, using the Built_In_Example configuration for Built_In_Example Projects.
3. WHILE execution mode is real-time and the Reference_Machine can sustain real-time stepping for the loaded model, THE Simulation_Worker SHALL advance simulation time at the wall-clock rate within a tolerance of 10 percent averaged over each 5-second interval. THE Simulation_Lab SHALL display the achieved real-time factor during every real-time Run. THE NAVTRACE SHALL make no real-time promise for a model the machine cannot sustain, and SHALL show the achieved factor instead (Batch 1B: the 500-body model reached at most 0.93 without recording).
4. WHILE execution mode is as-fast-as-possible, THE Simulation_Worker SHALL step the simulation without wall-clock pacing.
5. WHEN the developer presses Start on a Project with Simulation_Status Ready, THE Simulation_Lab SHALL begin a Run.
6. WHEN the developer presses Pause while Simulation_Status is Running, THE Simulation_Worker SHALL stop stepping and THE Simulation_Lab SHALL set Simulation_Status to Paused.
7. WHEN the developer presses Resume while Simulation_Status is Paused, THE Simulation_Worker SHALL continue stepping from the paused Simulation_State and THE Simulation_Lab SHALL set Simulation_Status to Running.
8. WHEN the developer presses Stop during a Run, THE Simulation_Lab SHALL end the Run, set Simulation_Status to Terminated, and finalise any Incident capture in progress with Capture_Status Partial.
9. WHEN the developer presses Restart, THE Simulation_Lab SHALL reset the simulation to the original initial conditions defined by the Run_Configuration (including initial robot position and fixed seed) and reset the state of the active Control_Profile (including waypoint progress and any controller internal state).
10. WHEN the developer presses Restart while an Incident capture is in progress, THE Flight_Recorder SHALL finalise the Incident with the evidence already received, set Capture_Status to Partial, record the actual post-event duration and record "Restart" as the reason, before the simulation is reset.
11. WHEN Restart completes, THE Simulation_Lab SHALL close the previous Run record with Simulation_Status Terminated and begin a new Run with a new Run identifier and an empty Rolling_Buffer.
12. THE Simulation_Lab SHALL keep Restart separate from incident replay, and Restart SHALL NOT restore any Incident Checkpoint.
13. WHERE "Critical incident stops simulation" is enabled, WHEN a Critical Detector triggers, THE Simulation_Lab SHALL stop stepping after the Post_Event_Window is captured.

### Requirement 14: Simulation Status

**User Story:** As a developer, I want an accurate simulation status, so that I always know what the run is doing.

#### Acceptance Criteria

1. THE Simulation_Lab SHALL display exactly one Simulation_Status from Ready, Validating, Compiling, Running, Paused, Capturing incident, Completed, Timed Out, Failed and Terminated at any time.
2. WHILE the Importer is validating files, THE Simulation_Lab SHALL display Simulation_Status Validating.
3. WHILE MuJoCo is compiling the model, THE Simulation_Lab SHALL display Simulation_Status Compiling.
4. WHILE the Flight_Recorder is recording a Post_Event_Window or saving an Incident, THE Simulation_Lab SHALL display Simulation_Status Capturing incident.
5. WHEN a Run meets the completion condition of its Control_Profile defined in Requirement 34 without a Runtime_Error_Event, THE Simulation_Lab SHALL set Simulation_Status to Completed.
6. WHEN a Runtime_Error_Event occurs, THE Simulation_Lab SHALL set Simulation_Status to Failed and display a human-readable error description.
7. WHERE the Differential_Drive_Profile is selected, WHEN a Run reaches its configured maximum duration or step count before the goal completion condition of Requirement 34 is met and no Runtime_Error_Event has occurred, THE Simulation_Lab SHALL end the Run with Simulation_Status Timed Out.
8. THE Simulation_Lab SHALL NOT set Simulation_Status Failed or Completed solely because a Run reached Timed Out.
9. WHERE the Actuator_Test_Profile or the Passive_Profile is selected, THE Simulation_Lab SHALL NOT set Simulation_Status Timed Out for any Run.
10. WHEN a Run ends with Simulation_Status Timed Out, THE Simulation_Lab SHALL display the configured limit that was reached and the distance of the robot base from the final waypoint.
11. THE Simulation_Lab SHALL keep the Capture_Status and Replay_Availability of every Incident captured during a Run unchanged by the final Simulation_Status of that Run, including Timed Out.

### Requirement 15: Live Monitoring and Telemetry

**User Story:** As a developer, I want to see what the robot is doing while the simulation runs, so that I can follow its behaviour in real time.

#### Acceptance Criteria

1. WHILE Simulation_Status is Running or Paused, THE Live_Monitor SHALL display robot position, linear velocity, angular velocity, wheel or actuator commands, joint positions, joint velocities, relevant contact information, simulation time, simulation step and Simulation_Status.
2. WHILE Simulation_Status is Running, THE Live_Monitor SHALL refresh displayed values at least 5 times per second.
3. WHILE a Run is active, THE Live_Monitor SHALL display a top-down trajectory of the robot base position.
4. WHILE a Run is active, THE Live_Monitor SHALL display telemetry charts for developer-selected Telemetry_Signals.
5. WHILE a Run is active, THE Live_Monitor SHALL display each enabled Detector with its current state (not triggered or triggered) and Pause, Resume and Stop controls.
6. THE NAVTRACE SHALL record only Telemetry_Signals during a Run, at a documented sample rate.
7. WHEN the developer selects a time on a telemetry chart, THE Live_Monitor SHALL display every recorded Telemetry_Signal value at the nearest recorded sample to that time.

### Requirement 16: Anomaly Detectors

**Status: partly built.** Detector_A exists. Detectors B and C are planned, not built in v0.1.

**User Story:** As a developer, I want understandable, configurable detectors, so that NAVTRACE flags the abnormal behaviour I care about without claiming to know its cause.

#### Acceptance Criteria

1. THE NAVTRACE SHALL provide, for each Detector, an enabled setting, a threshold, a duration where applicable, a Severity and a human-readable explanation.
2. WHEN Detector_A is enabled and the commanded linear speed magnitude stays above the configured command threshold while Measured_Movement stays below the configured movement threshold for the configured duration, THE Detector_A SHALL trigger and report "Possible robot stall".
3. WHEN Detector_B is enabled and a selected contact measurement exceeds the configured contact threshold for the configured duration, THE Detector_B SHALL trigger and report "Excessive contact detected".
4. THE NAVTRACE SHALL let the developer select which contact measurement and which body or geometry pair Detector_B evaluates.
5. WHEN Detector_C is enabled and the configured oscillation, yaw-rate or direction-change limit is exceeded for the configured duration, THE Detector_C SHALL trigger and report "Motion instability detected".
6. WHERE the Differential_Drive_Profile is selected, WHEN a Run reaches its configured maximum duration or step count before the goal completion condition of Requirement 34 is met, THE NAVTRACE SHALL raise a Timeout_Event at Severity Warning and THE Simulation_Lab SHALL end the Run with Simulation_Status Timed Out under Requirement 14.
7. WHEN MuJoCo reports a runtime error or the Simulation_Worker terminates unexpectedly, THE NAVTRACE SHALL raise a Runtime_Error_Event.
8. WHEN a Detector triggers, THE NAVTRACE SHALL record the Detector identity, configured threshold, configured duration, Severity, first-trigger simulation time and first-trigger simulation step.
9. THE NAVTRACE SHALL present each Detector report as an observed condition and include a statement that the cause is not determined, listing example possible causes (blocked route, insufficient torque, controller behaviour, model configuration) for Detector_A.
10. WHILE the Nominal_Example runs with default configuration, THE Detector_A, Detector_B and Detector_C SHALL remain untriggered.
11. WHILE the Robust_Example runs with default configuration, THE Detector_A, Detector_B and Detector_C SHALL remain untriggered, with contact below the Detector_B threshold permitted.

### Requirement 17: Rolling Buffer and Incident Capture

**User Story:** As a developer, I want NAVTRACE to keep recent history and preserve it when something goes wrong, so that I have evidence from before and after the incident.

#### Acceptance Criteria

1. WHILE a Run is active, THE Flight_Recorder SHALL maintain a Rolling_Buffer of Telemetry_Signals, Simulation_State snapshots and Control_History covering at least the Pre_Event_Window.
2. WHILE a Run is active, THE Flight_Recorder SHALL discard Rolling_Buffer entries older than the Pre_Event_Window so that Rolling_Buffer memory stays within a documented bound.
3. THE Flight_Recorder SHALL use a default Pre_Event_Window of 20 seconds and a default Post_Event_Window of 10 seconds of simulation time, and SHALL let the developer configure both.
4. WHEN a Detector triggers at a Severity enabled for capture under Requirement 31, THE Flight_Recorder SHALL preserve the Rolling_Buffer contents from the Replay_Start_Checkpoint to the trigger Step_Index as pre-event evidence.
5. WHEN pre-event evidence is preserved and the Run continues, THE Flight_Recorder SHALL record Telemetry_Signals and Control_History until the Post_Event_Window ends.
6. WHEN the Post_Event_Window ends, THE Flight_Recorder SHALL save the Incident to the Incident_Store.
7. WHEN an Incident is saved and the Run continues, THE Flight_Recorder SHALL continue monitoring with all enabled Detectors.
8. IF the Run ends before the Post_Event_Window ends, THEN THE Flight_Recorder SHALL save only the post-event evidence actually recorded, record the recorded post-event duration, and set Capture_Status to Partial.
9. IF the Run has been active for less than the Pre_Event_Window at trigger time, THEN THE Flight_Recorder SHALL save the available pre-event evidence and record the actual pre-event duration.
10. IF the Rolling_Buffer memory bound is reached before the full retained window can be held, THEN THE Flight_Recorder SHALL shorten the retained window to start at a later Checkpoint, SHALL set Capture_Status to Partial, SHALL record the shortened pre-event duration and the reason, and SHALL set Replay_Availability to Available from that later Checkpoint when the Control_History from it to the end of the evidence is gap-free, labelling the replay "partial replay" (Checkpoint 4 decision D4).

### Requirement 18: Incident Contents and Capture Status

**User Story:** As a developer, I want each incident to contain everything needed to understand and replay it, so that I can trust what NAVTRACE tells me about it.

#### Acceptance Criteria

1. THE Flight_Recorder SHALL include in each Incident a unique incident ID, Project identity, model identity, Model_Hash, Asset_Hashes, MuJoCo version, Run_Configuration, Detector name, threshold and Severity, and trigger simulation time and step.
2. THE Flight_Recorder SHALL include in each Incident the pre-event and post-event Telemetry_Signals, the Replay_Start_Checkpoint and any later Checkpoints in the Retained_Window, the Control_History with one entry for every simulation step in the Retained_Window (row k holds the control applied at state k, which produces state k+1), and relevant contact and actuator measurements.
3. WHEN every intended evidence item is saved, THE Flight_Recorder SHALL set Capture_Status to Complete.
4. IF one or more intended evidence items are missing and at least the incident metadata is saved, THEN THE Flight_Recorder SHALL set Capture_Status to Partial and list the missing items.
5. IF the incident metadata cannot be saved, THEN THE Flight_Recorder SHALL set Capture_Status to Failed, log the failure reason and notify the developer.
6. WHEN an Incident contains the model, approved assets, the Replay_Start_Checkpoint and a gap-free Control_History (one entry for every simulation step) from that Checkpoint to the end of the recorded evidence, and all stored hashes verify, THE NAVTRACE SHALL set Replay_Availability to Available.
7. IF an Incident lacks the model, any required asset, a Simulation_State snapshot or the Control_History required for replay, or a stored hash does not verify, THEN THE NAVTRACE SHALL set Replay_Availability to Unavailable and name the missing or mismatched item.
8. WHEN an Incident is saved, THE Incident_Store SHALL write the Incident to local disk so that the Incident remains readable after the Simulation_Worker and the NAVTRACE application exit.

### Requirement 19: Incident Library

**User Story:** As a developer, I want a list of saved incidents with filters, so that I can find the incident I need to investigate.

#### Acceptance Criteria

1. THE Incident_Library SHALL list each saved Incident with date and time, Project, triggering Detector, Severity, short event description, Capture_Status and Replay_Availability.
2. WHEN the developer applies a filter by Project, date range, Detector or Severity, THE Incident_Library SHALL list only Incidents matching every applied filter.
3. WHEN the developer clears all filters, THE Incident_Library SHALL list all saved Incidents.

### Requirement 20: Incident Detail View

**User Story:** As a developer, I want a clear incident detail view, so that I understand what happened, when, what the robot was doing and why NAVTRACE captured it.

#### Acceptance Criteria

1. WHEN the developer opens an Incident, THE Incident_Detail_View SHALL display a human-readable description of what happened.
2. WHEN the developer opens an Incident, THE Incident_Detail_View SHALL display a timeline marking the start of pre-event evidence, the trigger point and the end of post-event evidence.
3. WHEN the developer opens an Incident, THE Incident_Detail_View SHALL display recorded controls, motion, contacts and relevant measurements across the timeline.
4. WHEN the developer opens an Incident, THE Incident_Detail_View SHALL display the exact Detector condition, threshold, duration and Severity that caused the capture.
5. WHEN the developer moves the timeline cursor to a time, THE Incident_Detail_View SHALL display every recorded measurement at the nearest recorded sample to that time.
6. THE Incident_Detail_View SHALL display Capture_Status, Replay_Availability, replay controls, Comparison_Result and an export action.
7. THE Incident_Detail_View SHALL present the Detector report as an observed condition and display no automatic root-cause diagnosis.

### Requirement 21: Replay from Saved Physics State

**User Story:** As a developer, I want to replay an incident from its saved physics state and recorded controls, so that I can reproduce the behaviour after the original simulation has ended.

#### Acceptance Criteria

1. WHEN the developer starts replay of an Incident with Replay_Availability Available, THE Replay_Engine SHALL start a Replay_Process and compile the model from the model and assets stored with the Incident inside that Replay_Process.
2. WHEN replay starts, THE Replay_Engine SHALL restore the Replay_Start_Checkpoint of the Incident in the Replay_Process using the official MuJoCo state restoration API.
3. WHILE replay is running, THE Replay_Engine SHALL step MuJoCo physics and apply the recorded Control_History entries in their original order, one entry for each simulation step, starting at the Step_Index of the Replay_Start_Checkpoint.
4. THE Replay_Engine SHALL produce replay output from stepped MuJoCo physics, and SHALL use neither recorded screenshots, video nor recorded telemetry as the source of replayed motion.
5. WHEN the developer presses Pause during replay, THE Replay_Engine SHALL stop stepping.
6. WHEN the developer presses Resume during paused replay, THE Replay_Engine SHALL continue stepping from the paused state.
7. WHEN the developer scrubs the replay timeline to a time, THE Replay_Engine SHALL show the replayed measurements at that time.
8. WHEN the developer presses "Replay from start" during replay, THE Replay_Engine SHALL restore the Replay_Start_Checkpoint again and replay from that point. This control is separate from the Simulation_Lab Restart defined in Requirement 13.
9. WHILE replay is running, THE Incident_Detail_View SHALL display replayed measurements alongside original recorded measurements.
10. IF the developer requests replay of an Incident with Replay_Availability Unavailable, THEN THE Replay_Engine SHALL decline to start replay and display the missing or mismatched items.
11. IF the model stored with the Incident fails to compile during replay, THEN THE Replay_Engine SHALL set Comparison_Result to Replay unavailable and display the compilation error in human-readable form.
12. THE Replay_Engine SHALL start every replay from the Replay_Start_Checkpoint and SHALL NOT start a replay from only the trigger-time Simulation_State when presenting the replay as reproduction of the events preceding the trigger.
13. WHERE the developer starts a replay from a Checkpoint later than the Replay_Start_Checkpoint, THE Incident_Detail_View SHALL label the replay as a partial replay that begins after the start of the pre-event evidence.
14. WHEN a replay runs in an environment whose MuJoCo version, operating system or CPU architecture differs from the Incident record, THE Replay_Engine SHALL still step the recorded Control_History and THE Incident_Detail_View SHALL label the replay as "Environment differs — comparison only" and SHALL NOT label it as verified.

### Requirement 22: Replay Comparison

**User Story:** As a developer, I want replay compared with the original record using stated tolerances, so that I know whether the replay reproduced the incident.

#### Acceptance Criteria

1. WHEN replay finishes, THE Replay_Comparator SHALL compare the replayed robot trajectory and selected measurements with the original record at matching Step_Index values.
2. THE Replay_Comparator SHALL compute and display, for each compared signal, the maximum absolute difference, the root-mean-square difference and the first Step_Index at which the difference exceeds its Replay_Tolerance.
3. THE Replay_Comparator SHALL use these Replay_Tolerances: position 1e-6 m; joint angle 1e-6 rad; yaw 1e-6 rad; linear velocity 1e-5 m/s; angular velocity 1e-5 rad/s; simulation time 1e-9 s.
4. THE Replay_Comparator SHALL compute the yaw difference as the wrapped angular difference, so that two yaw values that differ by a multiple of 2 pi radians have a difference of zero.
5. WHEN the replay is a Same_Environment replay and every compared signal stays within its Replay_Tolerance, THE Replay_Comparator SHALL report Comparison_Result Matched.
6. WHEN the replay is a Same_Environment replay and any compared signal exceeds its Replay_Tolerance, THE Replay_Comparator SHALL report Comparison_Result Different and name each exceeding signal.
7. IF the replay MuJoCo version, the operating system or the CPU architecture differs from the value recorded in the Incident, THEN THE Replay_Comparator SHALL report Comparison_Result "Environment differs — comparison only", regardless of the size of the numerical differences.
8. WHEN THE Replay_Comparator reports "Environment differs — comparison only", THE Incident_Detail_View SHALL display the differing environment values, the per-signal differences of criterion 2 and a statement that replay verification is not claimed.
9. THE Replay_Comparator SHALL NOT report Matched or Different for a replay whose environment differs from the Incident record, and SHALL NOT apply any tolerance larger than those of criterion 3 to claim successful replay.
10. IF the replay cannot run or its evidence is missing or incompatible (replay failure, missing model, missing asset, hash mismatch, missing Checkpoint, Control_History Gap, or no overlap between replayed and recorded Step_Index values), THEN THE Replay_Comparator SHALL report Comparison_Result Replay unavailable with the reason.
11. THE NAVTRACE SHALL document the Replay_Tolerances for each compared signal and display them with the Comparison_Result.
12. THE NAVTRACE SHALL describe replay in user-facing text as tolerance-checked reproduction and make no claim of bit-identical replay across platforms.

### Requirement 23: Replay After Original Process Termination (Critical Acceptance Test)

**User Story:** As a developer, I want incidents to remain replayable after the simulation that produced them has gone, so that I can investigate at any later time.

#### Acceptance Criteria

1. WHEN an Incident with Replay_Availability Available has been saved and the original Simulation_Worker process has been terminated, THE NAVTRACE SHALL load the Incident from the Incident_Store.
2. WHEN that Incident is loaded after original process termination, THE Replay_Engine SHALL reconstruct the simulation from stored model, assets and Simulation_State, replay the Control_History, and THE Replay_Comparator SHALL report a Comparison_Result.
3. WHEN that Incident is loaded after the NAVTRACE application itself has been closed and relaunched, THE Replay_Engine SHALL replay the Incident and THE Replay_Comparator SHALL report a Comparison_Result.
4. WHEN the Incident_Example Incident is replayed in a Same_Environment, THE Replay_Comparator SHALL report Comparison_Result Matched.
5. WHEN the Incident_Example Incident is replayed in an environment that is not a Same_Environment, THE Replay_Comparator SHALL report Comparison_Result "Environment differs — comparison only".

### Requirement 24: Portable Incident Export

**Status: planned, not built in v0.1.**

**User Story:** As a developer, I want to export an incident as a self-contained package, so that I or a colleague can attempt replay on another machine.

#### Acceptance Criteria

1. WHEN the developer exports an Incident, THE Exporter SHALL write an Incident_Package containing the main model file, every approved asset, Model_Hash, Asset_Hashes, Package_Format_Version, MuJoCo version, simulation metadata, Simulation_State snapshots, Control_History, recorded measurements, Detector configuration and trigger information, replay metadata and Capture_Status.
2. THE Exporter SHALL include in an Incident_Package only files accepted by the Importer and files generated by NAVTRACE in documented data formats.
3. IF an Incident references a file that is a script, executable binary, shared library or plugin, THEN THE Exporter SHALL exclude the file, record the exclusion in the Incident_Package metadata and set the package's Replay_Availability according to Requirement 18.
4. WHEN an export completes, THE Exporter SHALL report the package location and size.
5. WHEN an Incident with Capture_Status Partial is exported, THE Exporter SHALL record the Partial status and the list of missing items in the Incident_Package.
6. THE Exporter SHALL record in the Incident_Package the MuJoCo version, operating system and CPU architecture of the original record, so that a replay on another machine can determine whether it is a Same_Environment.

### Requirement 25: Incident Package Import

**Status: planned, not built in v0.1.**

**User Story:** As a developer on another machine, I want to open an exported incident package, so that I can inspect and replay the incident without the original live process.

#### Acceptance Criteria

1. WHEN the developer opens an Incident_Package, THE Package_Importer SHALL verify the Package_Format_Version, Model_Hash and every Asset_Hash before allowing replay.
2. IF the Package_Format_Version is not supported, THEN THE Package_Importer SHALL reject the package and state the found and supported versions.
3. IF any stored hash does not match the packaged file, THEN THE Package_Importer SHALL set Replay_Availability to Unavailable and name the mismatched file.
4. WHEN the developer opens an Incident_Package, THE Package_Importer SHALL apply the file, path, XML and Import_Limit checks of Requirements 7 and 8 to the packaged model and assets.
5. WHEN an Incident_Package passes verification, THE Incident_Library SHALL list the imported Incident and THE Replay_Engine SHALL replay the Incident according to Requirement 21.
6. WHEN an Incident_Package is replayed on a machine whose MuJoCo version, operating system or CPU architecture differs from the package record, THE Replay_Comparator SHALL report Comparison_Result "Environment differs — comparison only" and SHALL NOT report Matched.
7. WHEN an Incident_Package is replayed in a Same_Environment, THE Replay_Comparator SHALL report Matched or Different under Requirement 22.
8. FOR ALL Incidents with Replay_Availability Available, exporting then importing the Incident_Package SHALL produce an Incident with equal metadata, equal Model_Hash and Asset_Hashes, equal Control_History and equal Simulation_State snapshots (round-trip property).

### Requirement 26: Incident Data Serialisation

**User Story:** As a developer, I want incident data stored in simple documented formats, so that saved incidents can be read back exactly and inspected outside NAVTRACE.

#### Acceptance Criteria

1. THE Incident_Store SHALL save incident metadata as JSON and numerical recordings (Telemetry_Signals, Simulation_State snapshots, Control_History) as NumPy arrays in a documented file layout.
2. WHEN an Incident is loaded from the Incident_Store, THE NAVTRACE SHALL parse the stored metadata and recordings into an Incident object.
3. IF stored incident data is malformed or truncated, THEN THE NAVTRACE SHALL report the Incident as unreadable with the file name and reason, and keep listing other readable Incidents.
4. FOR ALL valid Incident objects, saving then loading SHALL produce an equal Incident object, with Simulation_State snapshots equal value-for-value (round-trip property).

### Requirement 27: Local Operation and Responsiveness

**User Story:** As a developer on a modest Linux laptop, I want NAVTRACE to run locally and stay responsive, so that I can use it without cloud services or a powerful machine.

#### Acceptance Criteria

1. THE NAVTRACE SHALL run on the Reference_Machine with all project data and Incidents stored on the local disk and with no network connection required.
2. WHILE a Built_In_Example runs on the Reference_Machine, THE NAVTRACE SHALL respond to Pause, Resume and Stop controls within 500 milliseconds.
3. WHILE a Built_In_Example runs on the Reference_Machine in real-time mode, THE Simulation_Worker SHALL sustain the real-time rate defined in Requirement 13.3 for that example, and THE NAVTRACE SHALL display the achieved real-time factor. This criterion applies to the Built_In_Examples only, and makes no promise for imported models.
4. WHILE a Built_In_Example runs on the Reference_Machine, THE NAVTRACE SHALL keep combined resident memory of all NAVTRACE processes below 1.5 GB.
5. THE NAVTRACE SHALL execute at most one Simulation_Worker Run and at most one replay at a time.
6. IF the Simulation_Worker stops responding or exits, THEN THE NAVTRACE user interface SHALL remain operable and display the Runtime_Error_Event.


### Requirement 28: Local Service Architecture and Managed Storage

**User Story:** As a developer, I want NAVTRACE to run as a local service with its own managed storage, so that nothing leaves my machine and my original files stay untouched.

#### Acceptance Criteria

1. THE Local_Service SHALL bind only to the loopback address 127.0.0.1.
2. THE Local_Service SHALL serve the Web_UI as static HTML, CSS and JavaScript files without requiring an external network resource at runtime.
3. THE Simulation_Worker SHALL run MuJoCo stepping in a separate operating-system process from the Main_Process.
4. THE Main_Process SHALL host the Flight_Recorder and the Detectors.
5. THE NAVTRACE SHALL operate the Flight_Recorder, the Detectors and replay without any 3D viewer running.
6. WHERE the optional 3D viewer is enabled, THE NAVTRACE SHALL run the 3D viewer outside the recording path so that a viewer failure does not stop recording.
7. THE Incident_Store SHALL save incident metadata as JSON and numerical recordings as NumPy arrays under a NAVTRACE-managed local directory.
8. THE NAVTRACE SHALL compute the Model_Hash and each Asset_Hash with SHA-256.
9. WHEN an import completes with a Preflight_Report result of ready to simulate, THE Importer SHALL copy the main model file and every accepted asset into NAVTRACE-managed storage.
10. THE Importer SHALL leave every Original_File unmodified, including its contents, permissions and modification time.
11. WHEN a Run, a replay or a Preflight_Report uses an imported model, THE NAVTRACE SHALL use the NAVTRACE-managed copy and not the Original_File.
12. WHEN the developer removes a Project and chooses to keep its Incidents, THE Project_Manager SHALL keep the managed copies required to replay those Incidents.

### Requirement 29: Bounded Worker-to-Main Communication Protocol

**Status: partly built.** Queues and envelopes exist; gap detection and the full per-message queue policy are not covered by tests.

**User Story:** As a developer, I want a bounded and checkable message stream between the simulation process and the recorder, so that dropped data is detected and memory use stays bounded.

#### Acceptance Criteria

1. THE Simulation_Worker SHALL send each Worker_Message with a message type, a Sequence_Number and the Step_Index of the simulation step it describes.
2. THE NAVTRACE SHALL define the Worker_Message types Telemetry_Message, Checkpoint_Message, Control_Input_Message, Run_Status_Message and Worker_Exit_Message.
3. THE NAVTRACE SHALL limit each queue between the Simulation_Worker and the Main_Process to a documented Message_Queue_Bound. The bound counts messages, not rows: when a message carries K control rows (control batching), the worst-case backlog is K times the bound in rows.
4. WHEN a queue holding Checkpoint_Messages or Control_Input_Messages reaches its Message_Queue_Bound, THE Simulation_Worker SHALL pause stepping until queue space is available and SHALL NOT discard those messages.
5. WHEN a queue holding Telemetry_Messages is at its Message_Queue_Bound, THE Simulation_Worker SHALL discard the newest Telemetry_Message, which is the message it was about to enqueue, and THE Main_Process SHALL record a Gap for the discarded Step_Index range, derived from the Sequence_Number jump between the neighbouring received messages (Checkpoint 4 decision D6: drop-newest with `multiprocessing.Queue`).
6. THE Simulation_Worker SHALL send one Control_Input_Message for every simulation step, with the Step_Index k of the Control_Input_Message equal to the Step_Index of the state to which the control is applied.
7. WHEN the Main_Process receives a Worker_Message whose Sequence_Number is not exactly 1 greater than the previous Sequence_Number of the same message type, THE Main_Process SHALL record a Gap with the message type and the missing Sequence_Number range.
8. WHEN the Main_Process receives a Control_Input_Message whose Step_Index is not exactly 1 greater than the previous Control_Input_Message Step_Index, THE Main_Process SHALL record a Gap with the missing Step_Index range.
9. IF a Gap exists in the Control_History within the Retained_Window of an Incident, THEN THE Flight_Recorder SHALL set Capture_Status to Partial, set Replay_Availability to Unavailable and name the Gap in the Incident.
10. WHEN the Simulation_Worker ends a Run normally, THE Simulation_Worker SHALL send a Worker_Exit_Message containing the exit reason and the last Step_Index sent.
11. WHEN the Simulation_Worker process exits, THE Main_Process SHALL record the exit status (exit code or terminating signal) and whether a Worker_Exit_Message was received.
12. THE NAVTRACE SHALL document the Worker_Message layout, the Message_Queue_Bound values and the Gap-handling rules.
13. THE NAVTRACE SHALL carry Worker_Messages over `multiprocessing.Queue` (Checkpoint 4 decision D7). Control rows the worker produced but had not yet delivered when it ended are lost without a Sequence_Number or Step_Index trace, so the Main_Process SHALL treat the last received Step_Index (`last_step_received`) as the boundary of known evidence and SHALL NOT infer, record or claim any step beyond it.

### Requirement 30: Evidence Preservation on Worker Failure

**Status: partly built.** A worker killed during capture saves a Partial incident that still replays (tested). The heartbeat for hung workers is planned, not built in v0.1.

**User Story:** As a developer, I want the evidence already received to survive a crash of the simulation process, so that I can still investigate what happened before the crash.

#### Acceptance Criteria

1. WHILE a Run is active, THE Main_Process SHALL hold the Rolling_Buffer in its own memory and not in the Simulation_Worker.
2. IF the Simulation_Worker process exits without sending a Worker_Exit_Message, THEN THE Main_Process SHALL raise a Runtime_Error_Event at Critical Severity.
3. WHEN a Runtime_Error_Event is raised, THE Flight_Recorder SHALL save an Incident from the evidence already received, including the Rolling_Buffer contents from the Replay_Start_Checkpoint to the last received Step_Index.
4. WHEN the Incident for a Runtime_Error_Event is saved with at least the incident metadata, THE Flight_Recorder SHALL set Capture_Status to Partial and record the last received Step_Index and the Worker exit status.
5. IF the incident metadata for a Runtime_Error_Event cannot be saved, THEN THE Flight_Recorder SHALL set Capture_Status to Failed and notify the developer.
6. WHEN the Incident for a Runtime_Error_Event contains the Replay_Start_Checkpoint and a gap-free Control_History to the last received Step_Index, THE NAVTRACE SHALL set Replay_Availability to Available for the range up to that Step_Index.
7. THE Flight_Recorder SHALL record no post-event evidence for a Runtime_Error_Event in which the Simulation_Worker has exited.
8. WHILE the Simulation_Worker is not running, THE Local_Service SHALL remain responsive and keep all saved Incidents accessible.
9. THE Main_Process SHALL detect a Simulation_Worker that is alive but silent through a heartbeat (any Worker_Message, with a RUN_STATUS heartbeat while paused) and SHALL treat a heartbeat timeout of 2 seconds (configurable, pending verification with the real worker, decision D9) as an unexpected exit after terminating the worker.
10. WHEN the Incident for a Runtime_Error_Event is saved, THE Flight_Recorder SHALL record `last_step_received` as the boundary of the evidence, and THE NAVTRACE SHALL NOT report a tail Gap or any step after that boundary.

### Requirement 31: Event Severity Handling, Incident Grouping and Recovery

**Status: planned, not built in v0.1.**

**User Story:** As a developer, I want predictable rules for which events become incidents and how overlapping events are grouped, so that one problem produces one understandable incident.

#### Acceptance Criteria

1. WHEN a Detector at Severity Info triggers, THE NAVTRACE SHALL write an entry to the Run event log and SHALL NOT create an Incident by default.
2. WHEN a Detector at Severity Warning triggers, THE NAVTRACE SHALL write an entry to the Run event log and SHALL NOT create an Incident by default.
3. WHERE capture is enabled for a Detector at Severity Warning or Info, WHEN that Detector triggers, THE Flight_Recorder SHALL capture an Incident.
4. WHEN a Detector at Severity Critical triggers, THE Flight_Recorder SHALL capture an Incident by default.
5. WHEN a Runtime_Error_Event occurs, THE NAVTRACE SHALL treat the event as Severity Critical and capture an Incident under Requirement 30.
6. WHEN a Timeout_Event occurs, THE NAVTRACE SHALL treat the event as Severity Warning and apply criterion 2.
7. WHILE a capture window for an Incident is active, WHEN any capture-enabled Detector triggers, THE Flight_Recorder SHALL add a Trigger_Record to the active Incident and SHALL NOT create a second Incident.
8. WHEN a Trigger_Record is added to an active Incident, THE Flight_Recorder SHALL keep the Post_Event_Window end of the Incident measured from the first Trigger_Record.
9. THE Flight_Recorder SHALL treat a Detector as having recovered when its trigger condition has stayed cleared for the Recovery_Hold and no capture window is active.
10. THE NAVTRACE SHALL let the developer configure the Recovery_Hold, with a default of 2.0 seconds of simulation time.
11. WHEN a capture-enabled Detector that is a Contributor_Detector of the previous Incident triggers after Recovery of that Detector, THE Flight_Recorder SHALL create a new Incident.
12. WHEN a capture-enabled Detector that is a Contributor_Detector of the previous Incident triggers after the capture window of that Incident ended and before Recovery of that Detector, THE Flight_Recorder SHALL NOT create a new Incident and SHALL write an event log entry only.
13. THE Incident SHALL list its Trigger_Records in order of Step_Index.
14. WHEN a capture-enabled Genuinely_Different_Detector triggers after the capture window of the previous Incident ended, THE Flight_Recorder SHALL create a new Incident, including while a Contributor_Detector of the previous Incident has not yet reached Recovery.
15. WHILE a capture window for an Incident is active, WHEN a capture-enabled Genuinely_Different_Detector triggers, THE Flight_Recorder SHALL add a Trigger_Record to the active Incident and SHALL NOT create a new Incident.
16. THE Flight_Recorder SHALL determine whether a Detector is a Genuinely_Different_Detector solely by comparing the detector identity of the triggering Detector with the detector identity of every Contributor_Detector of the previous Incident.
17. WHEN a new Incident is created under criterion 14, THE Flight_Recorder SHALL select the Replay_Start_Checkpoint and Retained_Window of the new Incident according to Requirement 32, independently of the previous Incident.

### Requirement 32: Replay Checkpoint Retention

**User Story:** As a developer, I want the saved evidence to start from a restorable checkpoint at or before the retained window, so that replay reproduces the events leading up to the incident and not only the final state.

#### Acceptance Criteria

1. WHILE a Run is active, THE Simulation_Worker SHALL send a Checkpoint_Message at Step_Index 0 and at each Checkpoint_Interval thereafter, each containing a full integration-state Simulation_State captured through the official MuJoCo state API.
2. WHILE a Run is active, THE Flight_Recorder SHALL retain every Control_Input_Message from the Replay_Start_Checkpoint Step_Index to the current Step_Index, where a Checkpoint at Step_Index k is the state after k steps and the first retained control row is row k.
3. WHEN an Incident capture starts, THE Flight_Recorder SHALL select as Replay_Start_Checkpoint the latest Checkpoint whose simulation time is at or before (trigger simulation time minus nominal Pre_Event_Window).
4. IF no Checkpoint exists at or before (trigger simulation time minus nominal Pre_Event_Window), THEN THE Flight_Recorder SHALL select the Checkpoint at Step_Index 0 and record the actual pre-event duration.
5. THE Flight_Recorder SHALL extend the retained pre-event window back to the Replay_Start_Checkpoint, so that the retained pre-event duration can exceed the nominal Pre_Event_Window by less than one Checkpoint_Interval.
6. THE Flight_Recorder SHALL record in each Incident both the nominal Pre_Event_Window and the actual retained pre-event duration.
7. THE Flight_Recorder SHALL discard Rolling_Buffer entries only when their Step_Index is earlier than the Step_Index of the latest Checkpoint whose simulation time is at or before (current simulation time minus nominal Pre_Event_Window).
8. THE Flight_Recorder SHALL record in each Incident the Model_Hash, every Asset_Hash, the MuJoCo version, the simulation configuration and the Run_Configuration.
9. THE NAVTRACE SHALL describe replay as tolerance-checked reproduction and make no promise of bit-identical results across MuJoCo versions, CPU architectures or operating systems.

### Requirement 33: URDF Wheel Actuators (Conditional on Batch 1B)

**User Story:** As a developer with a URDF robot, I want NAVTRACE to add wheel actuators to an in-memory copy of my model, so that I can use differential-drive control without changing my URDF.

#### Acceptance Criteria

1. WHERE URDF support has been demonstrated by Batch_1B, THE Importer SHALL accept a supported `.urdf` model for import.
2. WHERE URDF support has been demonstrated by Batch_1B, WHEN a URDF model has no MuJoCo actuators, THE NAVTRACE SHALL add wheel actuators to an in-memory MuJoCo model specification through the official MjSpec model-editing API.
3. THE NAVTRACE SHALL leave the original URDF file and the NAVTRACE-managed copy unmodified when adding actuators.
4. WHEN the Model_Inspector proposes wheel joints for a URDF model, THE NAVTRACE SHALL require the developer to confirm the left wheel joint and the right wheel joint before adding actuators.
5. THE NAVTRACE SHALL require wheel radius in metres, wheel separation in metres and actuator control limits before adding actuators.
6. WHEN actuators have been added, THE NAVTRACE SHALL recompile and validate the modified in-memory model before allowing a Run.
7. IF recompilation or validation of the modified model fails, THEN THE NAVTRACE SHALL show the failure in human-readable form and keep the Start control disabled.
8. WHEN actuators have been added, THE NAVTRACE SHALL record the added actuators, the confirmed joints and the limits in the Project and in each Incident.
9. WHILE the modified model has not compiled and validated successfully, THE NAVTRACE SHALL offer only the Passive_Profile and withhold the Differential_Drive_Profile.
10. THE NAVTRACE SHALL describe wheel-joint identification as a suggestion that needs developer confirmation and SHALL make no claim that every robot wheel configuration is identified automatically.
11. Batch_1B demonstrated in-memory actuator addition for one fixture and its variants only (two driven wheels about the base y axis). THE NAVTRACE SHALL build Requirement 33 as written (decision D1, option U1), SHALL offer the Differential_Drive_Profile for a URDF model only when the compatibility gate passes, and SHALL otherwise offer the Passive_Profile only with the reasons shown. THE NAVTRACE SHALL state the supported subset plainly ("two driven wheels about the base y axis") and SHALL NOT claim that arbitrary URDF files are supported.
12. WHEN NAVTRACE adds URDF wheel actuators, THE NAVTRACE SHALL keep the Euler integrator, use a default velocity gain `kv` of 0.2, and SHALL reject any configuration where `kv * dt / wheel_inertia` is 1 or more (decision D5, option A).
13. THE NAVTRACE SHALL store the mesh files that the derived model uses with the derived model, and SHALL record the URDF-specific fields (added actuators, confirmed joints, limits, derived MJCF) in the incident metadata.

### Requirement 34: Goal Completion by Control Profile

**Status: partly built.** Differential-drive goal and Timed Out are implemented; the other profiles are planned, not built in v0.1.

**User Story:** As a developer, I want each run to complete according to what the profile is meant to do, so that observation runs are never reported as navigation failures.

#### Acceptance Criteria

1. WHERE the Differential_Drive_Profile is selected, WHEN the robot base has stayed within the Goal_Tolerance of the final waypoint for the Dwell_Period, THE Simulation_Lab SHALL complete the Run.
2. THE NAVTRACE SHALL let the developer configure the Goal_Tolerance and the Dwell_Period, with defaults of 0.15 m and 1.0 second.
3. WHERE the Actuator_Test_Profile is selected, WHEN the configured duration or step count is reached, THE Simulation_Lab SHALL complete the Run.
4. WHERE the Passive_Profile is selected, WHEN the configured duration or step count is reached, THE Simulation_Lab SHALL complete the Run.
5. WHERE the Actuator_Test_Profile or the Passive_Profile is selected, THE NAVTRACE SHALL NOT raise a Timeout_Event.
6. THE NAVTRACE SHALL NOT classify a Passive_Profile Run as a navigation failure.
7. WHERE the Differential_Drive_Profile is selected, WHEN a Run reaches its configured maximum duration or step count before the criterion 1 condition is met, THE Simulation_Lab SHALL end the Run with Simulation_Status Timed Out as defined in Requirement 14.
8. WHEN a Run ends with Simulation_Status Timed Out and a Critical Detector captured an Incident during that Run, THE Incident_Store SHALL keep that Incident with the Capture_Status and Replay_Availability determined by its own capture under Requirements 17 and 18.

### Requirement 35: Dependencies and Test Tooling

**User Story:** As a developer, I want a small, approved dependency set and no installation before approval, so that the project stays lightweight and under my control.

#### Acceptance Criteria

1. THE NAVTRACE SHALL depend only on the Approved_Dependencies.
2. THE NAVTRACE SHALL use httpx only in automated tests.
3. WHERE Plotly.js is used, THE Local_Service SHALL serve Plotly.js from local files.
4. WHERE property-based tests are written, THE NAVTRACE test suite SHALL treat Hypothesis as optional and SHALL run all required tests with pytest alone.
5. THE NAVTRACE SHALL cover each round-trip and invariant requirement with at least one pytest test using fixed example inputs.
6. THE NAVTRACE project SHALL install no dependency until the user approves the first implementation batch.
7. THE NAVTRACE project SHALL contain no Podman configuration, container hardening, pip-audit step, Trivy step or GitHub Actions workflow.
8. THE NAVTRACE test suite SHALL write files only inside the project directory, using the pytest base temporary directory `.tmp/pytest`.
9. THE NAVTRACE project SHALL track the file `.tmp/.gitkeep` in version control and SHALL ignore the remainder of `.tmp/` in Git once Git is initialised.

### Requirement 36: Feasibility Prototypes Before Implementation

**User Story:** As a developer, I want the core technical risks proven on small prototypes first, so that the product is not built on an unverified replay approach.

#### Acceptance Criteria

1. THE NAVTRACE project SHALL complete Batch_1A before starting implementation of the recorder, incident capture or replay features.
2. THE Batch_1A prototype SHALL load a tiny MJCF model, step the simulation, capture full integration-state Checkpoints, record the control input at every simulation step and save the recording to disk.
3. THE Batch_1A prototype SHALL terminate the original process, restore a Checkpoint in a fresh process, replay the recorded controls in original order and compare the replayed measurements with the original measurements.
4. THE Batch_1A prototype SHALL report the observed numerical drift and the limitations found.
5. THE Batch_1A prototype SHALL pin one MuJoCo version and record the version in its report.
6. THE NAVTRACE project SHALL perform the Batch_1B investigations separately from Batch_1A: representative URDF import, STL and OBJ mesh loading, in-memory actuator addition through MjSpec, Rolling_Buffer memory use, recording overhead with real-time pacing, and evidence preservation after a Simulation_Worker crash.
7. WHEN Batch_1A or a Batch_1B investigation finishes, THE NAVTRACE project SHALL report the result, measured values and unresolved limitations to the user.
8. IF Batch_1A fails to show matching replay within a tolerance, THEN THE NAVTRACE project SHALL stop and ask the user for a decision before further implementation.
9. THE Batch_1A and Batch_1B prototypes SHALL use no dependency outside the Approved_Dependencies.
10. Status as of 1 December 2026 (user decision at Checkpoint 2): Batch_1A is ACCEPTED, with all 11 tasks complete. Replay feasibility is established on the tested machine and the tiny model only. NAVTRACE SHALL make no claim of cross-platform replay feasibility or of feasibility for general models on the basis of Batch_1A.
11. Status as of 1 December 2026: only Batch_1B is approved as the next batch. THE NAVTRACE project SHALL NOT start recorder, incident capture or replay implementation until the user approves it after the Batch_1B report.

## Open Questions Requiring User Approval

Status key: **RESOLVED** entries record a user decision made on 1 December 2026. **OPEN** entries keep a proposal that is not approved. Numbering is unchanged.

**OQ-1. URDF imports and actuators. RESOLVED at Checkpoint 4 (decision D1, option U1).** MuJoCo's URDF parser ignores URDF transmissions, so a URDF import compiles with zero actuators.
*Decision:* Investigate adding wheel actuators to an in-memory model through MjSpec, with developer-confirmed wheel joints and required wheel radius, wheel separation and actuator limits (Requirement 33). Original URDF files are never modified. Batch_1B demonstrated this for one fixture and its variants. *Checkpoint 4 decision (D1, U1):* build Requirement 33 as designed. Differential drive is offered only when the compatibility gate passes; otherwise the model is Passive only, with reasons shown. The supported subset is stated plainly and no general URDF compatibility is claimed. Fallbacks F1 to F3 are not adopted; F3 (showing an MJCF actuator snippet) may be added later without redesign. Integrator and gain: Euler, `kv` 0.2, unstable values rejected (D5, option A).

**OQ-2. URDF/OBJ mesh support depends on MuJoCo version and paths. RESOLVED at Checkpoint 4 (decision D2).** OBJ and STL loading, and how URDF `package://` mesh URIs resolve, depend on the MuJoCo version.
*Decision:* Binary STL and OBJ only. ASCII STL is rejected with a clear NAVTRACE message. `package://` option P1: always rejected in the MVP (P2 and P3 not adopted). `file://` and `http://` always rejected. NAVTRACE runs its own preflight (path confinement, extension against content, size and mesh count) because MuJoCo does none. Affects Req 7.5, 7.11 to 7.14, 8.

**OQ-3. Definition of Measured_Movement for imported models. OPEN.**
*Proposal:* Measured_Movement is the planar linear speed of a developer-selected base body (default: the first free-joint body), taken from MuJoCo body velocity data. Detector_A is unavailable until a base body is selected. Affects Req 16.2.

**OQ-4. Detector_C threshold definitions. OPEN.**
*Proposal:* Three configurable sub-conditions: (a) absolute yaw rate above X rad/s for D seconds; (b) more than N sign changes of commanded or measured angular velocity within a W-second window; (c) more than N sign changes of linear velocity within a W-second window. Proposed defaults: yaw rate 3.0 rad/s for 1 s; 6 sign changes in 5 s. Affects Req 16.5.

**OQ-5. Default thresholds for Detector_A and Detector_B. OPEN.**
*Proposal:* Detector_A: commanded linear speed above 0.05 m/s while Measured_Movement is below 0.02 m/s for 2.0 s, Severity Critical. Detector_B: normal contact force above a per-example value tuned during Batch_1B or the example batch, Severity Warning. Affects Req 16.2, 16.3, 3.5.

**OQ-6. Where replay starts. RESOLVED 1 December 2026.**
*Decision:* Replay starts from the Replay_Start_Checkpoint, the latest full integration-state Checkpoint at or before the start of the nominal Pre_Event_Window. Replay never starts from only the trigger-time state (Requirements 21 and 32). "Replay from start" returns to that Checkpoint.

**OQ-7. Checkpoint interval and Rolling_Buffer memory bound. RESOLVED as configurable placeholders at Checkpoint 4 (decisions D3, D4).**
*Decided:* Control_History is recorded at every simulation step (Requirements 29.6 and 32.2).
*Checkpoint 4 decision (D3):* accept as configurable placeholders, marked pending: full Checkpoint every 1.0 s of simulation time plus Step_Index 0; Telemetry_Signals at 50 Hz; Rolling_Buffer safety bound 100 MB (Batch_1B measured 0.33 MB for the tiny model and 26.3 MB for the 500-body model at defaults). Queue bounds in messages: telemetry 500 (droppable), checkpoint 64, control 4096, status 64, command 16. Heartbeat timeout 2 s (D9, verify with the real worker). Command polling every 10 steps. Control batching K=1 in real-time mode, optional K=10 in as-fast mode. Buffer-limit behaviour (D4): shortened window, Partial, replay Available from the later Checkpoint, labelled partial replay (Requirement 17.10). Affects Req 15.6, 17.1, 17.2, 17.10, 29, 32.

**OQ-8. Numeric meaning of "responsive". OPEN, with Requirement 13.3 and 27.3 reworded at Checkpoint 4 (decision D8).**
*Proposal:* Control response within 500 ms; Live_Monitor refresh of at least 5 Hz; real-time rate within 10 percent only for models the machine can sustain, with the achieved factor always displayed; combined memory below 1.5 GB; incident list opens within 2 s with 100 stored incidents. Affects Req 13.3, 15.2, 27.2 to 27.4.

**OQ-9. 3D viewer in MVP. OPEN.**
*Decided part:* The 2D top-down trajectory is the MVP visual and the recorder does not depend on a 3D viewer (Requirement 28.5 and 28.6).
*Proposal:* An optional 3D view through the MuJoCo viewer for live runs and replay on demand. Confirm whether it is in the MVP at all.

**OQ-10. Local web UI versus desktop window. RESOLVED 1 December 2026.**
*Decision:* Local FastAPI service bound to 127.0.0.1 serving a lightweight HTML/CSS/JavaScript UI, with MuJoCo in a separate Simulation_Worker process (Requirement 28).

**OQ-11. Storage location and user model. RESOLVED 1 December 2026.**
*Decision:* Imported project files are copied into NAVTRACE-managed local storage and originals are never modified (Requirement 28). OPEN residual: exact directory paths (proposal `~/.local/share/navtrace/`, exports in `~/navtrace-exports/`, both configurable).

**OQ-12. Import of exported packages. OPEN.**
*Proposal:* Keep Incident_Package import (Requirement 25) in the MVP, because export is otherwise untestable on another machine. No user decision yet.

**OQ-13. Numeric Import_Limits. OPEN.**
*Proposal:* Single file 50 MB; total import 200 MB; 500 files; include depth 5; 200 meshes; compiled model up to 500 bodies, 500 joints, 2,000 geometries and 200 actuators. Affects Req 8.6.

**OQ-14. Behaviour of Restart. RESOLVED (confirmed by the user, 1 December 2026; supersedes the earlier proposal).**
*Decision:* Restart resets the simulation to the original initial conditions and resets the active controller. Restart is separate from incident replay (Requirement 13.9 to 13.12). Restart saves any in-progress capture as Partial with reason "Restart", closes the previous Run record as Terminated, and starts a new Run with a new Run identifier and an empty Rolling_Buffer. No residual question remains.

**OQ-15. Multiple incidents per Run and overlapping windows. RESOLVED 1 December 2026; REVISED by user confirmation (1 December 2026).**
*Decision:* Triggers during an active capture window, from any capture-enabled Detector, are grouped into one Incident as ordered Trigger_Records. After the capture window has ended, a Genuinely_Different_Detector (detector identity differs from every Contributor_Detector of the previous Incident) MAY create a new Incident even while a Contributor_Detector is still recovering. A Contributor_Detector needs Recovery (condition cleared for the Recovery_Hold, default 2.0 s of simulation time, configurable, and no capture window active) before it can open a new Incident. Its re-trigger before Recovery writes an event log entry only (Requirement 31). This replaces the earlier rule that required Recovery of every Contributor_Detector, and closes the question noted as open in the previous design draft.

**OQ-16. Info-severity events. RESOLVED 1 December 2026.**
*Decision:* Info events go to the event log only. Warning events go to the event log by default and capture is user-enabled. Critical events capture an Incident by default (Requirement 31).

**OQ-17. Timeout_Event and Runtime_Error_Event capture. RESOLVED 1 December 2026.**
*Decision:* The Main_Process holds the Rolling_Buffer. Runtime_Error_Event is Critical and captures whatever evidence exists with Capture_Status Partial or Failed (Requirements 30 and 31.5). Timeout_Event is Warning and follows the Warning rule (Requirement 31.6).

**OQ-18. "Goal" for imported models. RESOLVED 1 December 2026.**
*Decision:* Differential-drive navigation completes when the final waypoint is reached within the Goal_Tolerance and held for the Dwell_Period. Actuator test and passive observation complete at the configured duration or step count. Passive observation is never a navigation failure and raises no Timeout_Event (Requirement 34).

**OQ-19. Default Replay_Tolerances and cross-environment replay. RESOLVED 1 December 2026 (user decision at Checkpoint 2 after Batch_1A review; replaces the earlier proposal).**
*Decision:* Replay_Tolerances are position 1e-6 m; joint angle and yaw 1e-6 rad (yaw by wrapped angular difference); linear and angular velocity 1e-5 in their respective units; simulation time 1e-9 s (Requirement 22). The earlier proposal of 0.01 m and 0.01 rad for a different machine or MuJoCo version, reported as Matched with a note, is withdrawn and is not a criterion for claiming successful replay. Same_Environment replay yields Matched or Different. A replay whose MuJoCo version, operating system or CPU architecture differs yields "Environment differs — comparison only", which shows numerical differences and does not claim verification. Missing or incompatible evidence yields Replay unavailable.

**OQ-20. Removing a Project with Incidents. OPEN.**
*Proposal:* Ask the developer (Req 6.6). Default choice: keep Incidents, which stay replayable because the managed copies are kept (Requirement 28.12).

**OQ-21. Robust_Example contact semantics. RESOLVED 1 December 2026.**
*Decision:* Minor contact below the configured incident thresholds is allowed. Significant obstacles must be genuinely avoided, no Critical incident may occur, and collision detection must stay enabled (Requirement 3.2, 3.4 to 3.6).

**OQ-22. Waypoint_Follower obstacle handling. RESOLVED (confirmed by the user, 1 December 2026).**
*Decision:* The Robust_Example uses hand-placed waypoints, the Waypoint_Follower does no obstacle sensing or planning, collision detection stays enabled, and the robot must genuinely avoid significant obstacles (Requirement 3.2 and 3.6 to 3.8).

**OQ-23. Initial robot position for imported models. OPEN.**
*Proposal:* Supported only when the selected base body has a free joint; NAVTRACE sets planar x, y and yaw. Otherwise the field is disabled with an explanation.

**OQ-24. Tenth Simulation_Status "Timed Out". RESOLVED at Checkpoint 4 (decision D10).** DEVIATION FROM THE PRODUCT BRIEF: the brief lists nine statuses. The user's wording that a Differential_Drive Run reaching its limit ends as "Timed Out", not automatically Failed, adds a tenth (Requirements 14, 16.6 and 34).
*Decision (D10):* The tenth status is confirmed. Timeout_Event stays Warning. Critical incidents are captured independently and are not suppressed, downgraded or marked Failed by Timed Out. A timeout during an open capture finalises that capture as Partial with the actual post-event duration (Requirement 17.8).
