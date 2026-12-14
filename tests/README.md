# Test Suite (`tests/`)

Hermetic unit test suites verifying OMTS domain logic, YAML configuration
validation, SBL Behavior Tree structure, hardware adapters, and CLI tools.

## Running Tests

```bash
# Run all unit test targets offline (no live cluster or hardware required)
bazel test //tests/...

# Run a specific test suite with detailed error output
bazel test --test_output=errors //tests/unit:test_behaviors
```

## Unit Test Coverage (`tests/unit/`)

| Test Target | Module Under Test | Key Verifications |
| :--- | :--- | :--- |
| `test_config` | `src/core/config.py` | Strict YAML loading (`omts`, `lab_bb_01`), missing key rejection, optional `machine` section handling. |
| `test_behaviors` | `src/behaviors/*.py` | Master BT assembly (`bt.Loop` single/finite/continuous), optional `machine=None` node omission, segment-scoped collision rules, compliant touchdowns, and linear retracts across all 5 subtrees. |
| `test_hardware_adapters` | `src/hardware/*.py` | `Robot`, `RobotiqGripper`, `DioGripper`, `DioCncMachine`, and `OrbbecVision` skill generation, ADIO capability resolution, belief-world joint synchronization, collision exclusions (malformed or unknown `object:entity` names rejected), and `build_preplan_task`. |
| `test_infeed` | `src/core/infeed.py` | `PerceptionInfeedStrategy` and `GridInfeedStrategy` part acquisition lifecycle. |
| `test_tray` | `src/core/tray.py` | Row-major slot iteration, pitch offset math, and slot occupancy transitions. |
| `test_workpiece` | `src/core/workpiece.py` | Workpiece state machine transitions (`RAW` through `INSPECTED_OK`/`REJECTED`). |
| `test_dynamic_frame_calculator` | `src/utils/dynamic_frame_calculator.py`, `src/utils/math_utils.py` | 3D camera-to-root `Pose3` composition, short-side grasp alignment, geodesic $SO(3)$ quaternion selection, `list_frames()` update vs. create branching, and kinematics helpers. |
| `test_script_utils` | `src/utils/script_utils.py` | Source code extraction for `bt.PythonScript` and `min_safe_z` enforcement. |
| `test_execution_utils` | `src/utils/execution_utils.py` | Mapping between `SimulationMode` and `Executive.SimulationMode`. |
| `test_world_configs` | `configs/**/*.pbtxt`, `configs/**/*.textproto` | Protobuf syntax and schema validation for all cell `.pbtxt` world update files, calibration waypoints, and `.textproto` service configs/manifests. |
| `test_apply_scene_updates` | `tools/world/apply_scene_updates.py`, `tools/world/inspect_world.py` | Live `create_frame` → `update_transform` adaptation, simulator reset handling, and world/resource inspection. |
| `test_control_gripper` | `tools/gripper/control_gripper.py` | CLI argument parsing and gripper open/close task dispatch. |
| `test_control_machine` | `tools/machine/control_machine.py` | CLI argument parsing and CNC door/vise/cycle action execution. |
| `test_move_to_frame` | `tools/jogging/move_to_frame.py` | Frame discovery and Cartesian move execution. |
| `test_move_to_joint` | `tools/jogging/move_to_joint.py`, `tools/jogging/store_joint_config.py`, `tools/jogging/jog_interactive.py` | Joint configuration selection, belief + `init_world` persistence, and interactive jogging helpers. |
| `test_store_frame` | `tools/jogging/store_frame.py` | Capturing live tool transforms and updating `.pbtxt` frame definitions. |
| `test_calibrate_camera` | `tools/calibration/*.py` | Camera calibration skill parameter wiring. |
| `test_sample_calibration_poses` | `tools/calibration/sample_calibration_poses.py` | ICON arm part resolution, camera streaming, and manual waypoint recording. |
| `test_update_robot_kinematics` | `tools/calibration/update_robot_kinematics.py` | Robot kinematic calibration update utilities. |
| `test_door_model` | `src/core/door.py`, `models/printer/3d_printer.sdf` | Door angle convention (theta against q), the marker on the handle's plate and the design G handle geometry (bar visual against collision, the radial approach azimuth, the pane never between the robot and the bar), the SDF's `door_hinge_axis`, `handle_grip` and `aruco_1` frames and kinematics against `door.py`, `base_link`'s uniform-box inertia, and the SDF itself (self collision off, the door mesh over the pane collision, the door inertial on the pane, joint limits and efforts). |
| `test_open_door_behavior` | `src/behaviors/open_door.py`, `src/core/config.py` (`DoorConfig`), `tools/printer/open_door_bt.py` | Door tree steps in order (gripper opened before the first move), skills only, blackboard-bound printer pose, the look-pose Fallback (poses tried in order, each writing its own measurement, none located failing before any approach), the swing Branches (each gated by a `preplan_motion` of its exact parameters; a swing failing while executing, or none plannable, releases, backs off and fails), collision exclusions only on the moves touching the handle, a misspelled handle entity failing at build time, belief door angles, the `door:` config section's loading and validation (types, finiteness, marker keys, fallback look poses), and the runner's dump/outline/run paths and exit codes. |
| `test_arc_frames_math` | `skills/motion/arc_math.py` | `generate_arc_frames`' maths against the retired scripted door tool's (`knob_matrix`) in the door-test layout, frame names, angles and errors (step and RADIAL azimuth-jump limits on the first and last step, non-finite poses). |
| `test_arc_frames_skill` | `skills/motion/arc_frames_skill.py` | The `generate_arc_frames` skill against an in-memory object world: frame creation and update, footprint, and its error codes (inclusive limits, its own output frames as inputs, non-finite world poses, parameter errors before any world access). |
| `test_aruco_pose` | `skills/perception/aruco_pose.py` | ArUco corner detection (an id seen twice kept twice), IPPE pose and the viewing rule on synthetic images. |
| `test_detect_aruco_markers` | `skills/perception/aruco_skills.py` | The `detect_aruco_markers` skill's printer pose from the door marker on a synthetic image, the `camera` parameter, and its errors (face-on view, non-finite pose, missing intrinsics, no camera, bad viewing-rule overrides, non-8-bit images, intrinsics of another resolution, a marker seen twice, an unknown sensor before the capture); only the named sensor is captured; the look pose's viewing rule and the p95 error at the handle with 0.3 px corner noise. |
| `test_sync_door` | `tools/printer/sync_door.py` | Gazebo door and handle poses to the belief `door_hinge` and `crank_pivot` joints: writes only when Gazebo differs from the belief (and puts other writes back), non-finite angles skipped, read timeout, a failed belief write retried, `gz` EOF an error, real cells refused. |
| `test_door_tools` | `tools/printer/open_door_bt.py`, `tools/printer/control_door.py` | The door tools' safety checks: `open_door_bt` refuses unless the door is closed (belief and Gazebo; on a real cell only with `--allow_real --door_is_closed`, which then writes the belief door closed), the separate `--closed_tol_deg` and `--reach_tol_deg` (bounds, the `--tolerance_deg` alias), the exit code from Gazebo in simulation (the belief when Gazebo is unreadable), and its exit codes (2 bad flags, 6 setup failed); `control_door` defaults to `status`, `set` needs exactly one angle, rejects NaN and out-of-range angles and refuses writes on a real cell. |

