# Offline checks for the reBot cell

Scripts behind the reach and clearance numbers in `research/HANDOFF.md`. They
check frames and grasps for the reBot printer-tending cell without a
deployment, and analyse part motion recorded in Gazebo.

They read the cell from the checkout at run time, so an edited config is
checked without rebuilding:

* the printer's pose and the camera mount, from `configs/rebot/*.updates.pbtxt`;
* the printer's collision boxes and bed, from `models/printer/`;
* the arm's link collision meshes, from `models/rebot_b601_rs/`;
* the grasp tilt and pre-grasp offset, from `configs/rebot/app_config.yaml`.

Run them with `bazel run`, which also provides numpy and scipy.

The last section, [Camera tools](#camera-tools-realsense-checks-and-the-cube40-scene),
is about something else: tools that talk to a camera on the cluster (or read
what it captured) to check and calibrate a real set-up.

## What they model, and what they don't

* **Kinematics** (`kin.py`): the B601-RS joints copied from its SDF, with the
  tool at the gripper's `tool_frame`. IK is numeric: several seeds, and among
  the solutions, the one whose arm and camera are furthest from the printer.
  The motion planner may choose another.
* **Obstacles** (`cell.py`): the printer's collision boxes plus a plate under
  the heatbed's top surface. No ground, no self-collision, and no other
  objects.
* **Arm bodies:** points on each link's collision mesh (link2 to link6), plus
  boxes for the camera body and the gripper. The gripper box covers the
  fingers, so at a grasp it reaching the bed by a few millimetres is
  expected, not a collision.
* Distances are signed: negative means inside an obstacle. They agreed with
  the planner in the cases checked (link4 4 mm into the Prusa's front rail
  where the planner reported that collision), but treat them as a guide and
  confirm in simulation.

## Tools

| Target | What it does |
| --- | --- |
| `grasp_clearance` | Tilted grasp and pre-grasp over the bed, at offsets around the bed centre and at given yaws: reach, joint margin, and the closest arm or camera body to the printer. Use it after moving the printer or changing the grasp tilt. |
| `config_clearance` | Each body's distance to the printer at joint configurations, in the format of the planner's collision report (`Config: [...] in deg`). Use it to see what a failed plan hit. |
| `a_frames` | A's three frames (place, pre-place, approach) for a tilt, distance and bearing, with the joint margin at each. Prints positions and quaternions for `configs/rebot/scene.updates.pbtxt`. |
| `view_search` | Candidate `view` poses that reach, clear the printer, have a clear line of sight to the part, and see all four bed corners with depth. Also checks the committed `view`. |
| `cuboid_sweep` | Which cuboids the cell can grasp from the bed: sweeps sizes (z up, as printed) and yaws, replays the grasp `omts_app` publishes, and checks jaw width, fingers and palm against the part and printer on the approach and at the grasp, and reach. The grasp rule is the cell's own, `src/core/grasp_math.py`. |
| `part_trial` | Sets up a graspability trial in simulation with one test part (a cuboid or a cylinder, standing or lying): its placement on the bed, A's frames at its height, and an `app_config` naming it (see below). |
| `prompt_sweep` | Scores SAM 3 text prompts on saved camera images, offline on the CPU, with the pose estimator's own SAM 3 export, preprocessing and tokenizer: presence, regions over a threshold, and the part's score, rank and margin when its pixel box is given. Matches the cluster's first segmentation pass (see below). |
| `configure_cell` | Sets the printer distance, camera offset and target on the running cell, from `configs/rebot/cell_params.yaml` or flags: checks them, then writes the world update, `app_config` and registration script (`research/REBOT_OMTS_APP.md`). With `--apply`, the whole change is made by the `ai.omts.configure_cell` skill on the cluster (and the simulation synced) instead of a file. `--skip_checks` skips its (20 s) offline checks. With `--apply` it reads the live printer's pose first, because the skill moves `view` and the outfeed frames by the difference. A printer within 1 cm of the distance being applied says nothing. Otherwise it warns and, when the printer's parent is `root` (the default layout), goes on and moves it. It stops with exit 2 and changes nothing when the printer is attached to something else (the door-test or cube40 layouts), or when its parent cannot be read and `--printer_distance` was not given. A printer pose that cannot be read only warns. `--accept_printer_move` (or `--force`) goes on in every case. |
| `fill_outfeed` | Fills the outfeed line (`configs/rebot/cell_params.yaml`, `outfeed`): for each part, puts it on the bed with `configure_cell --apply --keep_parked`, then runs `omts_app`'s cycle for its spot, and stops at the first failure. The offline checks (about 36 s per part height, including the path through the outfeed's transit frame) run once before the first part. `--reset` first parks every part; `--first_spot` resumes. Section 5e of `research/HANDOFF.md`. It makes the same live-printer check once, before the first part, with the distance from `cell_params.yaml`, so an unreadable printer parent also stops it (`--accept_printer_move` or `--force` to go on). |
| `cell_limits` | Sweeps the printer distance and camera offset one at a time, with `configure_cell`'s checks. Results in `research/HANDOFF.md`, section 5d. |
| `safe_box_collision` | Writes `models/printer/safe_box_collision.xml`, the printer's collision as five boxes around the safe box in `models/printer/safe_box.json`, for `--//models/printer:collision=safe_box`. |
| `release_drift` | From a Gazebo pose recording: how far the part moved at each release, and how long each finger took to open. |

Examples, all from the repository root:

```bash
# Grasp clearance at two tilts, with the part 1 cm to the side
bazel run //research/tools:grasp_clearance -- --tilt 60 75 --dy 0 0.01

# What a failed plan hit (paste the Config line from the error)
bazel run //research/tools:config_clearance -- \
  "[-0.0754,-90.5722,-61.8224,1.2505,-0.1169,-0.0670]"

# A's frames at three distances
bazel run //research/tools:a_frames -- --radius 0.45 0.50 0.55

# View candidates, and a check of the committed view
bazel run //research/tools:view_search

# Graspable cuboids: sizes in mm, yaws in degrees
bazel run //research/tools:cuboid_sweep -- --sizes 20 40 60 80 95 --yaws 0 10 20 45 90
```

## Recording poses in Gazebo

`release_drift` reads Gazebo's pose topic recorded as JSON lines. Record while
`omts_app` runs, from a shell that can reach the cluster's simulation (the
same settings as the Gazebo GUI in `research/REBOT_OMTS_APP.md`):

```bash
export GZ_PARTITION=intrinsic_sim GZ_IP=10.42.0.1 \
  GZ_RELAY=$(kubectl get pod -n app-resources rs-gazebo-simulator-0 -o jsonpath='{.status.podIP}')
timeout 120 gz topic -e -t /world/default/pose/info --json-output > /tmp/poses.jsonl &
bazel run //src:omts_app -- --address=localhost:17080 \
  --config=configs/rebot/app_config.yaml --num_cycles=1
bazel run //research/tools:release_drift -- /tmp/poses.jsonl
```

The recording holds every model and link pose in the world, so other motion,
such as the fingers during a grasp, can be read from the same file.

## Graspability trials in simulation

`cuboid_sweep` predicts which cuboids are graspable; trials confirm it with
the real app. Deploy the cell with the test parts
([`models/test_cuboids/`](../../models/test_cuboids/),
[`models/test_cylinders/`](../../models/test_cylinders/)), which start parked
on the ground out of reach:

```bash
bazel run -c opt --//:perception_models --//:test_parts \
  --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR=$HOME/intrinsic-models/nvidia_pose_estimator \
  //:rebot_solution -- --address=localhost:17080
bazel run //tools/world:apply_scene_updates -- --address=localhost:17080 \
  --files --reset_sim
```

Then, per trial, write its files and run the commands the tool prints: apply
the world (the chosen cuboid on the bed and A's frames at its height),
register the part with the pose estimator (once per part and deploy, with
the generic prompt "object on a table" at threshold 0.25, which has worked
for every part so far, `research/HANDOFF.md` step 4c-2), and run one cycle:

```bash
bazel run //research/tools:part_trial -- \
  --part test_cuboid_80x20x40 --yaw 90 --out /tmp/trial
```

Afterwards, `apply_scene_updates --setup rebot --reset_sim` puts the default
part back on the bed and parks the test parts again. (`--files` with no file
names applies nothing; it only resets Gazebo to the current world.) Without
`--files` it applies every `configs/rebot/*.updates.pbtxt` alphabetically
except the files the default deploy does not load: the layouts (`cube40`,
`printer_door_test`) and the closed-door state. It names the files it skips,
and it puts the printer back at its default pose and, since `printer.updates.pbtxt`
reparents it to `root`, at its default parent too, whatever layout was deployed
(UNVERIFIED on a live cluster; the files and the unit test show it).
To restore a layout instead, pass `--files` with the base files first and the
one layout file last (`printer.updates.pbtxt`, `printed_part.updates.pbtxt`,
then e.g. `cube40.updates.pbtxt`), as the deploy applies them.

## Comparing SAM 3 prompts offline

`prompt_sweep` runs the pose estimator's SAM 3 export
(`NVIDIA_POSE_ESTIMATOR_MODELS_DIR`, `research/REBOT_OMTS_APP.md` quick start
step 2) on the CPU with onnxruntime, so prompts can be compared on saved
images in seconds each instead of a registration per prompt on the cluster.
Its scores matched the cluster's to three decimals. onnxruntime is not one of
the solution's Python dependencies; install it into a directory of its own
with the Python Bazel uses, once:

```bash
PY=$(ls -d $(bazel info output_base)/external/rules_python++python+python_3_11_x86_64-unknown-linux-gnu)/bin/python3
$PY -m pip install --target $HOME/.local/share/omts-onnxruntime onnxruntime
```

Save an RGB image from `view` (Gazebo's `/orbbec_camera/rgb` after a
`capture_images`, as in `research/REBOT_OMTS_APP.md`, Debugging), and give the
part's pixel box after the path to get its score, rank and margin:

```bash
PYTHONPATH=$HOME/.local/share/omts-onnxruntime \
  bazel run //research/tools:prompt_sweep -- \
  --image /tmp/box.png:604,363,676,439 \
  --prompt "object" --prompt "object on a table" --threshold 0.35
```

Loading takes a few seconds, each image about 6 s and each prompt well under
a second per image (32 CPU cores).

## Door angle from a Gazebo recording

`door_angle` reads recorded `/world/default/pose/info` JSON lines and prints the
door angle theta (0 closed, 180 open) and how far the printer base moved:
`bazel run //research/tools:door_angle -- /tmp/poses.jsonl [--every N]`.

## Camera tools: RealSense checks and the cube40 scene

These run against a camera on the cluster (`perception_check_solution`, the
camera under the instance name `perception_camera`) or on what it captured,
and are used to measure a real set-up (a tripod, a table and a wall) and copy
it into the simulated cell (`configs/rebot/cube40.updates.pbtxt`). Relative
paths are taken from the directory you run `bazel run` in.

| Target | What it does |
| --- | --- |
| `capture_camera` | Captures every sensor and saves it under `--out` (default: a new `capture_<timestamp>` folder in the current directory). Depth, float metres or 16-bit millimetres, is saved as `depth.npy` (float32, metres), `depth.png` (16-bit mm) and `depth.intrinsics.json` (the camera matrix and image size). Prints the share of pixels without a reading and the range. |
| `calibrate_scene` | One depth image of a table and a wall behind it gives the camera's height, pitch, roll and yaw to the wall, in a table frame. Reads `depth.npy` and the `depth.intrinsics.json` next to it (`--intrinsics FILE`, or `sim_d415`); `--depth_unit m\|mm\|auto`; refuses a size mismatch. Exits 1 and writes nothing when the planes are not square (more than 1 deg off 90: one image cannot tell a leaning wall, which leaves the pose right, from a sloping table, which tilts it; with `--level_table`, after checking the table with a spirit level, the limit is 5 deg and 1 to 5 deg is only a note), when under 80 % of a strip lies on its plane (an object in the rows) or too few pixels have a reading; `--force` writes anyway. Every JSON key, unit and frame is in the module docstring (`world_t_camera_body` is REP 103, x forward; `world_t_camera_optical` is the D415 model's body link). |
| `register_box` | Registers a pose estimator for a scene object (`ai.omts.<object>_estimator`, one per object, because the skill does nothing for an id that is already installed). Says whether it registered now or already had; exits 1 if the operation was canceled or suspended. |
| `estimate_box` | Captures and estimates the object's pose N times (`--repeats`) and prints each, the mean, spread (std and range per axis) and the largest rotation between two estimates; `--json` writes them. With `--calibration calibration.json` the pose is in the table frame with the true heading about the table normal and the tilt; without, only a camera-frame azimuth, labelled as such. `--symmetry 4` for a cube gives the heading modulo 90. `--size` defaults to the NxMxK mm in the object's name; `--sensor_ids` to the RealSense's `1,2`. The estimate is in the camera's frame: the tool composes it with the `--camera` object's pose and moves `--object` there, printing it in root too when the camera is not at root (the wrist D415: `--camera realsense_camera`); keep the arm still during the run. |
| `grasp_hover` | Step 7e on the real reBot: plans the grasp for `--object`'s pose in root (where `estimate_box` put it) with `ai.omts.plan_cuboid_grasp` and the real cube's settings (tilt 75, yaw symmetry 90, 60 mm pre-grasp), writes `hover_pregrasp`, `hover_grasp` and `grasp_hover` (the grasp `--hover_offset`, default 30 mm, back along the approach) under root, and prints each with its IK joints and limit margin (`kin.py`). Nothing moves: move with `//tools/jogging:move_to_frame --arm_part_name rebot`. |
| `view_scan` | Step 7d on the real reBot, offline: places the wrist D415 at a distance, elevation and azimuth from a target, turns that into a tool pose through the measured mount (`configs/rebot/real_arm/realsense_mount.updates.pbtxt`), and reports whether `kin.py` reaches it within the joint limits, its margin and the arm's lowest point. |
| `calibration_to_scene` | Turns a `calibrate_scene` JSON, and optionally an `estimate_box` JSON, into the numbers a scene update copies (camera height, pitch, roll, heading; the object's offset from the point under the camera, its heading and tilt) and prints a pbtxt `update_transform` for the object. |

Order of use, from the repository root:

```bash
bazel run //research/tools:capture_camera -- --out /tmp/capture
bazel run //research/tools:calibrate_scene -- \
  --depth_npy /tmp/capture/depth.npy --out /tmp/capture/calibration.json
bazel run //research/tools:register_box -- \
  --scene_object ai.intrinsic.test_cuboid_40x40x40
bazel run //research/tools:estimate_box -- --repeats 10 --symmetry 4 \
  --scene_object ai.intrinsic.test_cuboid_40x40x40 --object test_cuboid_40x40x40 \
  --calibration /tmp/capture/calibration.json --json /tmp/capture/estimate.json
bazel run //research/tools:calibration_to_scene -- \
  /tmp/capture/calibration.json --estimate /tmp/capture/estimate.json \
  --camera_root_xy 0.1953 0.0288 --object test_cuboid_40x40x40
```

The calibration's thresholds were chosen from synthetic experiments, listed in
`tests/unit/test_calibrate_scene.py` (`ThresholdExperiments`): 1 mm of depth
noise changes the wall-table angle by about -0.1 deg and 3 mm by -0.6 to -1.1
deg (10 synthetic scenes), so 2 mm of noise stays well inside the 1 deg limit
and 3 mm can reach it. The D415 rig's wall measured 88.9 deg (1.1 deg off
square), which the default limit refuses; with the table checked level,
`--level_table` accepts it with a note. A table tilted sideways (about the axis
towards the wall) does not change the angle and is not detected. A box in the
table rows shows as under 80 % inliers from about 10 mm of height. Not
detectable from one image: an object under about 8 mm tall in the table rows (up
to 7 mm of height error), or one covering all of them. Not tested on a real
RealSense in this repository.
