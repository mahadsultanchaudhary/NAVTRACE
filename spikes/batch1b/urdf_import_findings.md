# Batch 1B 3.1: URDF import findings

Environment: MuJoCo 3.17.0, numpy 2.5.5, Linux. Evidence: `tests/spikes/batch1b/test_urdf_import.py` (38 tests, all pass). Code: `spikes/batch1b/urdf_import.py`.

**Scope.** One hand-written fixture (`tests/fixtures/models/tiny_diffdrive.urdf`: base link, two continuous wheel joints, a fixed-joint caster, visual and collision geometry, one binary-STL visual mesh in `tests/fixtures/models/urdf_assets/`) plus small edited variants. This does not show that URDF import is supported in general.

## Supported for this fixture (tested)

| Finding | Result |
| --- | --- |
| Compiles with `MjModel.from_xml_path` | Yes |
| Compiles with `MjSpec.from_file(...).compile()` | Yes. Both routes give identical structure. |
| Actuators | **0** (`nu == 0`). The `<transmission>` block creates none. |
| Bodies and joints via the model | Default load lists only `world`, `left_wheel`, `right_wheel`; joints `left_wheel_joint` and `right_wheel_joint`, both hinge, axis (0,1,0), unlimited. |
| `continuous` joint | Hinge, `limited=False`. |
| `revolute` joint with `<limit>` | Hinge, limited, range from the file. |
| `revolute` without `<limit>` | Loads without error, unlimited. |
| Missing `<axis>` | Defaults to (1,0,0). |
| `<transmission>`, `<gazebo>` | Silently ignored, no error or warning. |
| `<mimic>` | **Honoured**: becomes one joint equality constraint (`neq == 1`). It is not ignored. |
| `<mujoco><compiler .../></mujoco>` inside `<robot>` | Honoured: `meshdir`, `discardvisual`, `fusestatic` all took effect. |
| Visual vs collision geometry | Visual geoms get `contype=0`, group 1. Collision geoms get `contype=conaffinity=1`. |
| `discardvisual` | Without the `<mujoco>` extension, visual geoms (and so the mesh) are dropped. With `discardvisual="true"`, 4 geoms instead of 8. |
| Contacts and floor | No floor geom is created, and no contact pairs or excludes. A floor must be added. |
| Inertial missing on a moving link | Loads. Mass and inertia come from the link's geometry. The mass is not 0.2. |
| `floating`, `planar`, `prismatic` joint types | Load (smoke check only: joint types and body presence). |
| Binary STL mesh with relative path and `meshdir` | Loads (1 mesh). |

## Important behaviours that affect NAVTRACE

1. **The URDF root link is welded to the world, with no free joint.** With default settings `base_link` is fused into `world`, and so is the fixed-joint `caster`. The base mass (2.0 kg) is lost (`world` mass 0.0). The robot cannot move. Setting `fusestatic="false"` through the URDF `<mujoco>` extension keeps the bodies (`base_link`, `caster` appear, mass 2.0) but still adds no free joint.
2. **In-memory fix works for this fixture.** `spec = MjSpec.from_file(urdf); spec.compiler.fusestatic = False; spec.body("base_link").add_freejoint(); spec.compile()` gives a free-base model (`nq == 9`, still `nu == 0`). Adding a plane geom and stepping 1500 steps gives finite state with the base resting at floor level. The file on disk is unchanged. Actuator addition is not covered here.
3. **Derived MJCF string depends on mesh files.** `spec.to_xml()` keeps `meshdir="urdf_assets"` and mesh file names. `MjModel.from_xml_string(xml)` from another working directory fails with `Error opening file 'urdf_assets/chassis_visual.stl'`. It works when the mesh bytes are passed in `assets={"chassis_visual.stl": bytes}`. A stored derived model must therefore be loaded with assets supplied (or from a directory containing the meshes).
4. **MuJoCo does not confine mesh paths.** An absolute mesh path and a `../../outside/o.stl` path both load. NAVTRACE's own path-confinement check (Requirement 8) must reject them before MuJoCo is called.
5. **A second root link** is not rejected. Its geometry becomes static geometry in the world (`ngeom` +1) and the link does not appear as a body.

## Failures (exact MuJoCo text, identical on both routes)

| Case | Error text |
| --- | --- |
| Malformed XML (missing `</robot>`) | `XML parse error 15:\nError=XML_ERROR_PARSING ErrorID=15 (0xf) Line number=2` |
| Missing mesh file | `Error: Error opening file 'urdf_assets/nope.stl'` |
| Bad `meshdir` | `Error: Error opening file 'nonexistent/chassis_visual.stl'` |
| Unknown joint type (`wobbly`) | `XML Error: invalid joint type in URDF joint definition\nElement 'joint', line 55` |
| Joint parent link not defined | `XML Error: URDF joint parent or child missing\nElement 'joint', line 55` |
| Zero-length joint axis | `Error: axis too small in joint\nElement name 'left_wheel_joint', id 0` |
| Moving link with `<mass value="0"/>` | `Error: mass and inertia of moving bodies must be larger than mjMINVAL\nElement name 'left_wheel', id 1\nThe static bodies of the spec were fused before this error, and remain so.` |
| Moving link with no inertial and no geometry | Same mass error, naming the link (`ghost`). |
| Link cycle (fixed joint back to the root) | `XML Error: URDF body not found\nElement 'link', line 6` (message does not mention a cycle) |
| `package://tiny/urdf_assets/x.stl` mesh | `Error: Error opening file 'package:/tiny/urdf_assets/chassis_visual.stl'` (MuJoCo does not resolve `package://`; note the collapsed slash) |
| `file:///...` mesh | `Error: Error opening file 'file:/...'` |

A zero-mass link joined by a fixed joint was not separately tested as a failure; a fixed child with no inertial loaded fine (it was fused).

## NOT tested (no claim made)

xacro or any macro input; `<mimic>` multiplier/offset semantics and solver behaviour; planar, floating and prismatic joints beyond loading; multiple disconnected trees and reordering of links; `<dynamics>` damping and friction; `<safety_controller>`; `<calibration>`; collision-filtering and self-collision behaviour of the real robot; mesh `scale`, OBJ, DAE, ASCII STL and corrupt meshes (task 3.2 covers meshes); non-tiny or non-mobile robots; URDF models from third parties; URDF file encodings; URDF `<material>`/colours; loading a URDF through `MjModel.from_xml_string` with several assets; actuator injection and wheel-joint confirmation (a later task); other MuJoCo versions.

## Implication for OQ-1

Loading a URDF with zero actuators and listing its joints works for this fixture, which supports Requirement 33.1's first step. A URDF needs two in-memory edits to be usable as a mobile base: unfuse the root and add a free joint (shown here), and add actuators (not investigated here). The fallbacks F1 to F3 remain undecided pending the actuator investigation.
