# Batch 1B 3.3: in-memory actuator addition through MjSpec

Environment: MuJoCo 3.17.0, numpy 2.5.5, Linux. Code: `spikes/batch1b/urdf_actuators.py`. Evidence: `tests/spikes/batch1b/test_urdf_actuators.py` (53 tests, all pass; full suite 236 passed).

**Scope.** One hand-written URDF fixture (`tests/fixtures/models/tiny_diffdrive.urdf`, two continuous wheel joints, a fixed-joint caster, one STL visual mesh), the Batch 1A MJCF fixture (`tiny_diffdrive.xml`, already has wheel actuators) and small edited variants. This does not show that URDF actuator addition works for URDF models in general.

## Verdict

**In-memory wheel-actuator addition is demonstrated for this fixture and the listed variants.** On that evidence the fallbacks F1 to F3 (Requirement 33.11) are not triggered by a technical failure. Whether they are still wanted as a safety net for URDFs outside the tested cases is the user's decision. The exact tested and untested cases are below.

## Workflow demonstrated (Requirement 33)

| Step | Result |
| --- | --- |
| Required inputs (left joint, right joint, radius, separation, ctrl min, ctrl max, base body; `kv` and `force_limit` optional) | Each missing field, non-positive radius or separation, NaN/inf, string or bool value, and `ctrl_min >= ctrl_max` gives a `FieldError` naming the field. Nothing is loaded or edited. All missing at once lists all seven. |
| Load URDF into `MjSpec` | `fusestatic=False` is set, and a free joint is added to the base body in memory (only if the base has no joint and hangs off the world). Origin file is only read. |
| Probe compile and gate | Gate runs on the compiled probe model before anything is added (see gate table). |
| Add two velocity actuators | `spec.add_actuator(trntype=mjTRN_JOINT, target=<joint>, gaintype=FIXED, gainprm=[kv], biastype=AFFINE, biasprm=[0,0,-kv], ctrllimited=1, ctrlrange=[min,max])`, plus `forcelimited/forcerange` when `force_limit` is given. Result: `nu == 2`, `nq == 9`, gain/bias/range as set. |
| Recompile | `compile_spec` returns a readable message that keeps MuJoCo's own text. On failure the result has `start_enabled=False` and only Passive offered. |
| Drive | Scripted `(v, w)` converted to wheel velocities `(v -/+ w*sep/2)/radius` times the wheel sign. |
| Derived MJCF | `spec.to_xml()` (2047 characters here). |
| Recompile derived string | Works with `MjModel.from_xml_string(xml, assets)`. |
| Original unchanged | SHA-256, mtime and mode of the URDF and the STL are identical before and after (test on a managed copy and on the repo fixtures). The URDF still has no MuJoCo actuators. |

## Behaviour of the actuated model (fixture, `kv=0.2`, ctrl limit +-20 rad/s, radius 0.05, separation 0.22, floor added)

| Command | Observed | Commanded |
| --- | --- | --- |
| Forward 0.3 m/s for 2 s | x = 0.54 m (about 90%), y and yaw within 0.01 | 0.60 m |
| Reverse -0.3 m/s for 1 s | moves backward, y within 0.01 | |
| Turn in place 1.0 rad/s for 2 s | yaw 1.7 rad (about 85%), displacement under 0.05 m | 2.0 rad |
| Arc 0.2 m/s, 0.5 rad/s for 3 s | moves forward and to the left (x 0.44, y 0.32, yaw 1.27 at `kv=0.2`) | |

Motion is 10 to 15 percent short of the ideal kinematics, because of the velocity servo lag, wheel slip and the caster's friction. Positive `w` is counter-clockwise (left turn), assuming base +x forward and +y left. A wheel radius that disagrees with the geometry is accepted and simply scales motion (0.10 instead of 0.05 halves the distance): the radius is not cross-checked against geometry.

### `kv` and the Euler integrator (new finding)

The Batch 1A fixture uses `kv=2` with `implicitfast`. The URDF compiles with MuJoCo's default Euler integrator. With `kv=2`, the actuated URDF diverges within 16 ms ("Nan, Inf or huge value in QACC", base z and velocities of order 1e3). Euler treats the actuator damping explicitly, so `kv * timestep / wheel_inertia` must stay below about 1 (`kv=2` gives 8.2). The spike therefore uses a default `kv=0.2` (ratio 0.8) and rejects, with a named-field `kv` error, any value with ratio >= 1 under Euler. `kv=0.5` (ratio 2.05) happened to run finite in the three drive scripts, so the limit is conservative. With `implicitfast` and `kv=2` the same model drove stably (x 0.58 m, yaw 1.92 rad); that was checked once by hand and is not covered by a test, and the spike does not edit the integrator. A production implementation must decide the default `kv` and whether to touch the integrator. `kv` is recorded in each injected actuator.

## Derived MJCF string

- **It needs the mesh files.** `to_xml()` keeps `meshdir="urdf_assets"` and bare mesh file names. `from_xml_string(xml, {})` fails with `Error opening file ...` (reported as "The stored derived model could not be compiled. MuJoCo reported: ..."). Supplying `assets={"chassis_visual.stl": bytes}` works. The spike's `collect_assets` reads those bytes from the managed model directory, confines them to it (a mesh resolving outside, or missing, is a readable error), and returns them. An incident for a URDF-origin project must store the derived MJCF string plus these mesh files in its `model/` directory and pass them as `assets` when replaying.
- **Equivalence.** Same `nq, nv, nu, nbody, njnt, ngeom, nmesh`, timestep, integrator, actuator gain/range. Body masses equal within rtol 1e-6. Scripted 3.5 s run (forward, arc, reverse arc) from the in-memory model and from the derived model: not bit-identical (text round trip), but max differences are x 3e-9 m, y 3e-9 m, z 2e-10 m, yaw 1.7e-8 rad, velocities 1.7e-8, yaw rate 1.8e-7. All are inside the approved tolerances (1e-6 m, 1e-6 rad, 1e-5), and 1.8e-7 is the closest margin (against 1e-5). Longer runs or contact-rich scenes could amplify the text rounding. Not tested.
- **Therefore** the derived string, not the in-memory spec, must be the model that the recording run, the incident and the replay all use. The Run should compile the derived string too, so the original record and the replay start from identical numbers.

## Replay consequence

On the derived model (loaded from the string plus assets): `mj_stateSize(mjSTATE_INTEGRATION)` is 66 for both the in-memory model and the derived model. `mj_getState` at 250-step checkpoints, then `mj_resetData` + `mj_setState` on a fresh model and stepping the recorded controls (row k applied at state k), reproduced the recorded measurements exactly (max difference 0 on all columns) from a checkpoint at step 1000, in the same process and in a fresh Python process that loaded only `derived.mjcf.xml`, the mesh bytes and the `.npz`. Same machine, same MuJoCo only; no cross-environment claim. This is a minimal local recorder, not the Batch 1A recorder.

## Compatibility gate (Differential_Drive_Profile)

Offered only when all hold; otherwise `profiles_offered == ["passive"]`, no actuator is added, and the readable reasons are returned. `start_enabled` stays true because the unmodified model compiled (Passive can run).

| Case | Result |
| --- | --- |
| Both wheel joints exist, distinct, hinge, lateral axis, left on +y, right on -y, base body exists | Offered |
| Non-existent joint name | Withheld: "left_joint 'no_such_joint' does not exist in the compiled model ..." |
| Fixed URDF joint (`caster_joint`) | Withheld: does not exist (a fixed joint is fused away or is not a MuJoCo joint) |
| Same joint for left and right | Withheld: "left_joint and right_joint are the same joint" |
| Non-existent base body | Withheld |
| Slide joint (URDF `prismatic`, with limits) | Withheld: "is a slide joint" |
| Ball joint (MJCF variant) | Withheld: "is a ball joint" |
| Free joint | A URDF `floating` wheel joint does not compile at all: `free joint can only be used on top level`. Start disabled at the probe compile. The gate's "free joint" message exists but is not reachable by any variant tested. |
| Wheel axis not lateral (axis `1 0 0`) | Withheld: "axis is not lateral in the base frame" |
| Left and right swapped | Withheld: "left and right may be swapped" |
| Missing mesh | Probe compile fails with MuJoCo's text (`Error opening file ...`), `start_enabled=False`, Passive only offered, nothing added |
| Malformed URDF | "The model could not be loaded", nothing offered, nothing raised |
| Compile failure after adding actuators | Only tested at helper level: `compile_spec` on a spec with an actuator targeting a missing joint returns "The model after adding wheel actuators could not be compiled. MuJoCo reported: ... no_such_joint". No end-to-end input I tried (validated inputs) triggers a post-injection failure on the fixture. |

The extra gate conditions (lateral axis, left on +y) go beyond what was listed. They exist because the drive sign and turning direction assume them. A real model with another forward axis would be withheld, not mis-driven.

## Sign convention

The command sign depends on the wheel axis in the base frame. With axis +y, positive wheel velocity drives the base forward. The spike computes `sign = +1 if axis_y(base frame) > 0 else -1` per wheel. Tested: both axes flipped (`0 -1 0`) gives signs (-1, -1) and drives forward 0.54 m straight. One axis flipped gives (+1, -1) and drives forward straight, whereas a naive same-sign command spins the robot (yaw over 1 rad, x under 0.3 m). Production code needs this per-wheel sign, recorded in the metadata (`wheel_signs`). Only axes along +/-y were tested.

## Native MJCF actuators

`tiny_diffdrive.xml` (velocity actuators already on both wheels): no duplicates added (`nu` stays 2, `injected_actuators == []`, `present == False`, `native_actuators_used == True`), and drives forward 0.6 m (observed within 0.5 to 0.65). Withheld when only one wheel is actuated ("NAVTRACE does not mix native and added actuators") and when the native actuators are torque `motor` actuators ("not a single velocity actuator"). Two actuators on one wheel is withheld by the same reason, by code reading, not by a test.

## Metadata for `project.json` / `incident.json`

`BuildResult.metadata["derived_model"]` (JSON-serialisable, tested): `present`, `file` (to be set by the Project store), `injected_actuators` (name, type, target_joint, kv, ctrlrange, forcerange), `confirmed_left_joint`, `confirmed_right_joint`, `wheel_radius_m`, `wheel_separation_m`, `actuator_limits` (`ctrl_min`, `ctrl_max`, `force_limit`), plus extra keys this spike needed: `base_body`, `native_actuators_used`, `wheel_signs`, `in_memory_edits`, `source_sha256`, `asset_files`. The design schema lacks `base_body`, `wheel_signs`, `kv`, `in_memory_edits` and `asset_files`; they should be added if URDF projects are kept.

## NOT tested (no claim made)

Other URDFs (any third-party robot, xacro output, multi-tree models, models with several wheels or a caster driven by a joint); non-differential layouts (four-wheel, Ackermann, omni, mecanum, tracked, wheels not along base y, forward axis other than base +x); axes other than +/-y; revolute wheel joints with limits; `<mimic>` wheels; wheel radius or separation cross-checked against geometry; `forcerange` behaviour under load; other integrators or timesteps beyond the one `implicitfast` hand check; long runs or contact-heavy drive for derived-vs-in-memory drift; OBJ or multiple meshes in the derived assets; names that collide with existing actuator names; URDF with existing actuators of other kinds; the real worker/recorder path (a minimal local equivalent was used); other MuJoCo versions or platforms; whether a URDF `<transmission>` should seed the wheel suggestions (MuJoCo ignores it, so the Inspector would need its own reading).

## Changed files

- `spikes/batch1b/urdf_actuators.py` (new)
- `tests/spikes/batch1b/test_urdf_actuators.py` (new)
- `spikes/batch1b/urdf_actuators_findings.md` (new)
