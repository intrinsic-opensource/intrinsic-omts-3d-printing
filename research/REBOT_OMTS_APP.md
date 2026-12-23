# Running OMTS on the reBot

How to deploy the reBot printer-tending cell and run OMTS's own app
(`omts_app`) on it, with the wrist camera locating the part (milestone 2,
`HANDOFF.md` section 5b). It assumes the OMTS solution already deploys and
runs on this machine: Bazel and the local cluster at `localhost:17080` work.

The cell is a Seeed reBot Arm B601-RS with its pinch gripper and an Orbbec
Gemini 335Le on its wrist, a Prusa Core One printer model in front of it,
facing the arm (`models/printer`), and a printed part.
Each cycle, the arm looks at the printer's bed from a `view` pose, the pose
estimator finds the part, picks it and releases it at a spot of the outfeed line
on the ground to the robot's right (see "Outfeed line" below). Simulation only.
Without the config's `outfeed` section, the cycle is the earlier one: the part is
set down at A on the ground behind the robot, picked up again and put back on the
bed at a random offset, so the next cycle has to find it again.

**Before you start:**

* **Printer API and skills (no motion).** The reBot deployment includes the
  PrusaLink service (it reads each print job's G-code and builds its STL) and
  five skills (printer status and readiness, job model ready, and lowering a
  finished print's bed, off unless `--//:printer_unload_bed_z_mm` is set). Follow the
  [step by step](../tools/printer/README.md#step-by-step): a separate mock
  printer, one `curl` upload, and a live skills monitor. That exercise needs
  no perception models.
  Do not launch `omts_app` for it: the app below is not yet gated on these
  skills, and the Executive runs only one operation at a time.
* **GPU memory.** The pose estimator needs at least 16 GB of dedicated GPU
  memory: it peaks at about 15.3 GB with the reBot's config, which lowers the
  FoundationPose batch, and with nothing else on the GPU. Intrinsic's default
  config runs out of memory on 16 GB. 24 GB leaves room for the default config
  and other GPU programs; on a Jetson, whose memory is shared with the system,
  plan for 32 GB or more. Measured on one RTX 4090 Laptop GPU with one part
  registered (`HANDOFF.md` step 3b).
* **SAM 3 access.** The pose estimator segments with Meta's SAM 3, which is
  gated: request access to [facebook/sam3](https://huggingface.co/facebook/sam3)
  on HuggingFace and accept the license. Approval is manual and can take a
  while.

## Quick start

### 1. Get the code

The reBot cell is on the `added-rebot-solution` branch of
[intrinsic-opensource/intrinsic-omts-3d-printing](https://github.com/intrinsic-opensource/intrinsic-omts-3d-printing):

```bash
git remote add opensource https://github.com/intrinsic-opensource/intrinsic-omts-3d-printing.git
git fetch opensource
git switch -c added-rebot-solution --track opensource/added-rebot-solution
```

### 2. Export the SAM 3 model (once per machine)

1. Log in to HuggingFace on this machine:

   ```bash
   python3 -m pip install --user --break-system-packages -U huggingface_hub
   ~/.local/bin/hf auth login   # paste a Read token
   ```

2. Export the model with Intrinsic Core's script, at the commit OMTS pins (see
   `HANDOFF.md` section 2 for the checkout). Its pinned dependencies need
   Python 3.12 or older; on a newer system Python, give it a 3.12 environment
   first (Bazel's copy works once OMTS has been built; run `bazel info` from
   the OMTS checkout):

   ```bash
   PY312=$(ls -d $(bazel info output_base)/external/rules_python++python+python_3_12_x86_64-unknown-linux-gnu)/bin/python3
   $PY312 -m venv ~/intrinsic-models/sam3_export_venv
   cd ~/intrinsic-core
   ./intrinsic_perception/intrinsic/perception/service/nvidia_pose_estimator/scripts/prepare_sam3_models.sh \
     --output-dir ~/intrinsic-models/nvidia_pose_estimator \
     --venv-dir ~/intrinsic-models/sam3_export_venv
   ```

   This downloads the checkpoint and writes four ONNX files and a vocabulary
   (3.3 GB) to `~/intrinsic-models/nvidia_pose_estimator`.

### 3. Deploy

Deploy the solution with the pose estimator's models, then reset the
simulation so Gazebo rebuilds its world with the gripper and camera (a deploy
alone does not):

```bash
bazel run -c opt --//:perception_models \
  --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR=$HOME/intrinsic-models/nvidia_pose_estimator \
  //:rebot_solution -- --address=localhost:17080
bazel run //tools/world:apply_scene_updates -- \
  --address=localhost:17080 --files --reset_sim
```

This replaces whatever solution is deployed. The first deploy uploads 4 GB of
models. The arm starts folded at `park_left` (its resting pose, turned to the
left, away from the printer) and the part in the middle of the printer's bed.

Wait for two things before going on; rerun each command until it prints a
line:

```bash
# The arm is enabled (a few seconds after the reset)
kubectl -n app-resources logs --since=2m rs-gazebo-simulator-0 | grep "\[rebot\] Now enabled"
# The pose estimator has loaded its models onto the GPU
# (several minutes the first time, under a minute later)
kubectl -n app-resources logs rs-nvidia-pose-estimator-service-0 | grep "Server listening"
```

Redeploying the same solution restarts nothing, so the arm stays enabled and
no new line appears; drop `--since=2m` to see the earlier one.

### 4. Register the part (`omts_app` does it for you)

The registration tells the pose estimator which object to look for: the
part's model, a text prompt and a confidence threshold. It is stored on the
cluster as an asset, which a deploy removes.

**`omts_app` registers it for you**: with a `vision.registration` section in the
cell config (`configs/rebot/app_config.yaml` has one), the perception step
first calls the `ai.omts.register_pose_estimator` skill (`skills/perception/`),
which does nothing when the estimator is already registered. After a deploy,
the first run registers it (a minute or so), and later runs skip it. So skip to
step 5.

To register by hand instead (a cell without that section, the standalone
`detect`-style checks below, or to see the training output), run:

```bash
bazel run -c opt \
  --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR=$HOME/intrinsic-models/nvidia_pose_estimator \
  @intrinsic-core//intrinsic_perception/intrinsic/perception/service/ioc_train_service/tools:register_using_ioc_train_service -- \
  --address="localhost:17080" \
  --scene_object_id="ai.intrinsic.rebot_printed_part" \
  --pose_estimator_id="ai.intrinsic.rebot_printed_part_on_table_025" \
  --refinement_iters=5 --confidence_threshold=0.25 --visibility_threshold=0.15 \
  --text_prompt="object on a table"
```

It ends with `Complete! Pose estimator ai.intrinsic.rebot_printed_part_on_table_025 saved.`

The prompt is deliberately generic, so the same registration works for any
printed part tried so far: SAM 3 proposes the regions it takes for an object
on a table, one to three in the scenes tried, FoundationPose fits the part's
mesh to each, and the estimator returns them best fit first, which is the
estimate the app uses. Each region costs a pose search of about 2.6 s, so
finding the part takes 3 to 8 s. The threshold of 0.25 sits above the small
regions of a dense scene (single cubes of a test grid score 0.20 or less) and
well below the weakest part so far (0.45); a part scoring under it would not be
found (`HANDOFF.md` step 4c-2).

To change the prompt, threshold or model, register under a new id. Registering
again under an existing id reports success but keeps the old settings until a
deploy removes the registration, and the service also caches them until it
restarts.

### 5. Run `omts_app`

```bash
bazel run //src:omts_app -- --address=localhost:17080 \
  --config=configs/rebot/app_config.yaml --outfeed_spot=0
```

It prints `Execution successful`; a cycle takes about 55 s, 5 to 8 s of it finding the part.
With the `outfeed` section, one run is one cycle: `--num_cycles` other than 1 is
refused, because a loop would release at the same spot again with nothing on the
bed. To fill the line, use `research/tools:fill_outfeed` (below). For the repeating
set-down-at-A cycle, remove the `outfeed` section from the config; then
`--num_cycles=3` loops it and `--num_cycles=0` repeats until stopped. That cycle:

1. moves to `view`, finds the part on the bed and picks it with a grasp
   tilted 75° (the reBot cannot reach straight down into the printer, and
   a steeper grasp brings its wrist into the printer's front rail);
2. sets it down at A on the ground behind the robot and picks it up again
   (OMTS's load and unload steps, at A instead of a machine);
3. puts it back on the bed within 4 x 2 cm of the centre, turned up to ±5°,
   so the next cycle has to find it again.

Watch it in the Gazebo GUI (see "Look through the camera" below for how to
open it against the cluster).

Further runs continue from wherever the last one left the part. `--reset_sim`
starts the run from the belief world instead, which first resets Gazebo to it
(about 2 s; ignored on a cluster that is not simulated); it is off by default,
so a run does not wipe a simulation state you want to keep. The app does not
reset the world otherwise, though: if a run fails while the part is in the gripper,
the part stays attached to the arm in the planner's world, and the next run
fails with collisions or "could not find a path". Put the part back in the
middle of the bed, which also reattaches it to the world and folds the arm:

```bash
bazel run //tools/world:apply_scene_updates -- --address=localhost:17080 \
  --files $PWD/configs/rebot/printed_part.updates.pbtxt \
  $PWD/configs/rebot/scene.updates.pbtxt --reset_sim
```

## Debugging

Optional checks of the camera and the pose estimator on their own, without
running the app. Both start from a deployed cell with the part on the bed
(quick start step 3; put the part back as in step 5 if a run moved it).

### Look through the camera

Move the arm to `view`:

```bash
bazel run //tools/jogging:move_to_frame -- --frame=view --arm_part_name=rebot
```

The camera, which sits above the gripper, then sees the whole bed from just
outside the printer's front, about 0.36 m from the bed centre.

To see an image:

1. Open the Gazebo GUI against the cluster's simulation:

   ```bash
   export GZ_PARTITION=intrinsic_sim GZ_IP=10.42.0.1 \
     GZ_RELAY=$(kubectl get pod -n app-resources rs-gazebo-simulator-0 -o jsonpath='{.status.podIP}')
   gz sim -g
   ```

2. Add an **Image Display** (plugins menu, top right) and pick the topic
   `/orbbec_camera/rgb` (or `/orbbec_camera/depth/image`).
3. Trigger a capture. The simulated camera publishes only when something
   captures, which is what `capture_images` does. OMTS has no command-line
   capture tool yet, so for now run the skill from a short script in the
   environment of a built OMTS tool:

   ```bash
   bazel build //tools/jogging:move_to_frame
   R=$PWD/bazel-bin/tools/jogging/move_to_frame.runfiles
   RUNFILES_DIR=$R $R/_main/tools/jogging/_move_to_frame.venv/bin/python3 -c '
   from intrinsic.solutions import deployments
   s = deployments.connect(address="localhost:17080")
   s.executive.run(s.skills.ai.intrinsic.capture_images(
       camera=s.resources["orbbec_camera"], sensor_ids=[1, 4]))'
   ```

   It prints `Execution successful`, and the image display updates.

What to expect in the image:

* The bed fills the middle with the part on it, and the printer's frame,
  towers and toolhead around it.
* The whole bed has depth: its near edge is about 0.27 m from the camera,
  past the depth sensor's 0.25 m minimum. Parts of the printer's front that
  are closer have none.
* The gripper is out of view.

### Estimate the part's pose

With the arm at `view` and the part registered (quick start step 4):

```bash
bazel run -c opt \
  --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR=$HOME/intrinsic-models/nvidia_pose_estimator \
  @intrinsic-core//intrinsic_perception/intrinsic/perception/service/ioc_pose_estimator:run_pose_estimation -- \
  --address=localhost:17080 --service_name=nvidia_pose_estimator_service \
  --camera_name=orbbec_camera \
  --pose_estimator_id=ai.intrinsic.rebot_printed_part_on_table_025
```

It prints detections in the camera frame, best first. With the part in the
middle of the bed, the first scores about 1.0 and sits about 0.36 m straight
ahead; any others, poor fits on other regions, score 0.05 or less.

## Deploy without perception

Without the SAM 3 export, deploy the plain solution; everything but the pose
estimator works (the service does not start, so `omts_app` cannot find the
part):

```bash
bazel run -c opt //:rebot_solution -- --address=localhost:17080
```

## Deploy for the real arm

`--//:rebot_hardware=real` builds the cell for the real B601-RS on CAN: the
actuator_chain hardware module on the realtime node, ICON at 200 Hz, no Gazebo
([`research/REAL_ARM.md`](REAL_ARM.md#2-deploy-and-run)). It needs the library
checked out at `../actuator_chain` and `--config=rebot_real` (`.bazelrc`: it
builds the module from that checkout instead of the in-repo stub and sets
`--//:rebot_hardware=real`; run it from the repository's root), and its module
config is one specific arm's (`configs/rebot/real_arm/README.md`). Have someone
at the arm with the E-stop.

```bash
bazel run -c opt --config=rebot_real \
  --//models/printer:bed=mockup --//models/printer:collision=safe_box \
  --//models/printer:door=closed \
  //:rebot_solution -- --address=127.0.0.1:17080
```

The printer flags are the real runs' cell: the mockup bed, the collision
around the printer's safe box (with the detailed collision every grasp was
refused, [`research/REAL_ARM.md`](REAL_ARM.md#the-printer)) and the door
closed.

Without the USB-CAN adapter the arm's module reports "CAN interface 'can0': No
such device" and ICON stays down. Deploy the plain solution to go back to
simulation.

With the wrist D415 instead of the Orbbec
([`research/REAL_ARM.md`](REAL_ARM.md#the-d415)), its driver as a service (the
bundle built as `services/realsense_driver/README.md` says), the test parts for
the 40 mm cube's scene object, and the pose estimator's models:

```bash
bazel run -c opt --config=rebot_real \
  --//models/printer:bed=mockup --//models/printer:collision=safe_box \
  --//models/printer:door=closed \
  --//:camera=realsense --//:realsense_driver --//:test_parts \
  --//:perception_models \
  --repo_env=REALSENSE_DRIVER_BUNDLE=$HOME/.cache/omts/realsense_driver/realsense_driver.bundle.tar \
  --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR=$HOME/intrinsic-models/nvidia_pose_estimator \
  //:rebot_solution -- --address=127.0.0.1:17080
```

The camera is the `realsense_camera` instance (the camera tools take
`--camera realsense_camera`). On the real arm the D415 needs its driver:
`--//:camera=realsense` with `--//:realsense_driver`. On the simulated arm
`--//:camera=realsense` alone mounts the simulated D415 on the wrist as the
`wrist_camera` instance, with its mount (the unload flow, `tools/printer/README.md`);
the driver flag is ignored there. The real arm with the RealSense but without
its driver, or the Orbbec with the driver, fails analysis.

### Run on the real arm

With someone at the E-stop, from the repository's root, after the deploy
above (details, faults and recovery:
[`research/REAL_ARM.md`](REAL_ARM.md#2-deploy-and-run)):

```bash
# Open the door (it is closed), pick and set down the cube, close the door.
bazel run //tools/printer:open_door_bt -- --address=127.0.0.1:17080 \
  --config=configs/rebot/app_config_real.yaml --door_is_closed --allow_real
bazel run //src:omts_app -- --address=127.0.0.1:17080 \
  --config=configs/rebot/app_config_real.yaml
bazel run //tools/printer:close_door_bt -- --address=127.0.0.1:17080 \
  --config=configs/rebot/app_config_real.yaml --door_is_open --allow_real
```

Jog with `//tools/jogging:move_to_joint --robot_name=rebot --ignore_is_settled`
(`tools/jogging/README.md`). Recovery:

* After switching from simulation, if ICON waits for its module, delete the
  `rs-icon-0` pod.
* After a fault: `inctl icon clear-faults` (twice if needed), then
  `inctl icon enable`.
* Before planning again after a fault, an E-stop or the arm moved by hand,
  set the belief world's joints to the sensed ones:
  `bazel run //tools/world:sync_joints_from_icon -- --address=127.0.0.1:17080 --write`.

On that build, one cycle finds the 40 mm cube on the bed with the D415, picks
it and releases it at A, as one tree on the cluster
(`research/REAL_ARM_CLUSTER_PICK.md`, step 1). Its config,
`configs/rebot/app_config_real_perception.yaml`, holds only what differs from
`app_config_real.yaml` (`base:`). The tree registers the cube's estimator
first, with the "black cube" prompt:

```bash
bazel run //src:omts_app -- --address=127.0.0.1:17080 \
  --config=configs/rebot/app_config_real_perception.yaml
```

Not yet run on the arm (2026-12-21). Have someone at the E-stop. The tree
syncs the world's joints from ICON first, waits for the jaws and checks that
they hold the cube, and backs out to `view` if the pick fails partway (steps
2 to 5 of that plan).

To start the same tree with no host process, store it on the solution and
start it from the frontend or `inctl` (step 6). A deploy removes it, so store
it again after each deploy:

```bash
bazel run //src:omts_app -- --address=127.0.0.1:17080 \
  --config=configs/rebot/app_config_real_perception.yaml \
  --save_process=ai.omts.rebot_pick
```

## Pick the measured 40 mm cube

The `cube40` layout puts the real 40 mm cube in the cell at the pose the
RealSense measured, with the printer out of reach behind the robot
(`configs/rebot/cube40.updates.pbtxt`; the camera tools that took the
measurement are in `research/tools/README.md`, "Camera tools"). One cycle finds
the cube from `view` with the simulated wrist camera, picks it from the ground
and releases it at outfeed spot 0. It needs the pose estimator's models (quick
start step 3), and the cell config `configs/rebot/app_config_cube40.yaml`.

The steps are those of the quick start, with the layout flag on the deploy:

1. Deploy with the layout (this replaces the deployed solution), then reset
   the simulation so Gazebo rebuilds its world with the cube and the printer
   where the layout puts them (quick start step 3: a deploy alone does not):

   ```bash
   bazel run -c opt //:rebot_solution --//models/printer:layout=cube40 \
     --//:perception_models \
     --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR=$HOME/intrinsic-models/nvidia_pose_estimator \
     -- --address=localhost:17080
   bazel run //tools/world:apply_scene_updates -- \
     --address=localhost:17080 --files --reset_sim
   ```

   `--files` with no file names applies nothing and only resets Gazebo to the
   belief world, which the deploy has already set to the layout.

2. Wait for the arm to be enabled and the estimator to have its models, with
   the two `kubectl` commands of quick start step 3.

3. Run one cycle. The first run registers the cube's estimator itself (a minute
   or so; the config's `vision.registration`, quick start step 4):

   ```bash
   bazel run //src:omts_app -- --address=localhost:17080 \
     --config=configs/rebot/app_config_cube40.yaml
   ```

4. To run again, put the cube back where the layout has it and reset Gazebo to
   it. (`omts_app --reset_sim` would not do: it resets Gazebo to the belief
   world, which by then has the cube at the outfeed.) Wait for the arm to be
   enabled again, then repeat step 3:

   ```bash
   bazel run //tools/world:apply_scene_updates -- --address=localhost:17080 \
     --files "$PWD/configs/rebot/cube40.updates.pbtxt" --reset_sim
   ```

`apply_scene_updates --setup rebot` skips the layout files (`cube40`,
`printer_door_test`) and the closed-door state (`printer_door_closed`), so it
restores the default printer pose and parent (`printer.updates.pbtxt` reparents
it to `root`; checked in the files and a unit test, UNVERIFIED on a live
cluster); it prints what it skipped.
`test_parts.updates.pbtxt` is still applied (its rules for objects that are not
deployed are skipped). `configure_cell --apply` uses `--printer_distance` if
given, else `printer_distance_m` from `configs/rebot/cell_params.yaml`
(0.5895 m), and `fill_outfeed` always the latter: on the default layout a
mismatch only warns, but with a layout that reparents the printer (cube40,
door test) they refuse unless you pass `--accept_printer_move`.

## Go back to the normal reBot cell

Deploy without the layout flag (the default layout puts the printer in front
of the arm and the printed part on the bed), then reset the simulation as in
quick start step 3 and wait for the arm and the estimator:

```bash
bazel run -c opt --//:perception_models \
  --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR=$HOME/intrinsic-models/nvidia_pose_estimator \
  //:rebot_solution -- --address=localhost:17080
bazel run //tools/world:apply_scene_updates -- \
  --address=localhost:17080 --files --reset_sim
```

Then run `omts_app` with `configs/rebot/app_config.yaml` (quick start step 5).

## Go back to OMTS

```bash
bazel run -c opt //:omts_solution -- --address=localhost:17080
```

## Troubleshooting

| Symptom | Fix |
| --- | --- |
| First move fails with `move_robot` "connection refused" | The arm is not enabled yet; wait for "[rebot] Now enabled" (quick start step 3). |
| Gazebo shows no camera, or the gripper doesn't move | Gazebo still has the old world; run the reset in quick start step 3. |
| The deploy fails with "large file references cannot be processed; AssetArtifacts is unavailable: DeadlineExceeded" | A DNS search domain with no working nameserver (seen with NetBird's `netbird.selfhosted`) makes every lookup of `localhost` hang for about 15 s, longer than the deploy tool's 10 s probe. Pass `--address=127.0.0.1:17080` instead of `localhost:17080`, or fix the VPN's DNS. |
| `rs-nvidia-pose-estimator-service-0` keeps restarting | The models are missing: deploy with `--//:perception_models` and `--repo_env` (quick start step 3). |
| Every call fails with "failed to get workcell status ... dial tcp 10.43.0.1:443: connect: no route to host" | The cluster's own address changed (a new DHCP lease on Wi-Fi) while k3s kept advertising the old one for its API. A restart of k3s fixes it once; to stop it recurring, pin k3s to an address that does not depend on the network: a dummy interface holding a private address (for example `10.99.0.1/32`, via NetworkManager) and `node-ip`, `advertise-address` and `tls-san` set to it in `/etc/rancher/k3s/config.yaml`, with a systemd drop-in that makes k3s wait for the interface. |
| Pose estimation fails with "0 detections" (SAM 3's best score is far under the threshold) right after a deploy | A deploy that did not restart the simulator leaves Gazebo as the last run left it, while the belief world is reset, so the camera does not see the part. Run `apply_scene_updates --files --reset_sim` (quick start step 3) and wait for the arm to be enabled again, or start the run with `omts_app --reset_sim`, which resets Gazebo to the belief world first. |
| Pose estimation fails because the estimator is not found | A deploy removed the registration. `omts_app` registers it itself when the cell config has `vision.registration`; otherwise register by hand (quick start step 4). |
| `omts_app` fails with a collision between `rebot_printed_part` and the printer, or "could not find a path" | A failed run left the part attached to the arm; put it back on the bed (end of quick start step 5). |
| Pose estimation fails with "Failed to create TensorRT execution context" | The GPU ran out of memory. The reBot's service config already uses a smaller FoundationPose batch for a 16 GB GPU; close other GPU programs, or lower `batch_size` further in `configs/rebot/nvidia_pose_estimator_config.textproto`. |
| `move_to_frame` reports "IK solver couldn't find any solutions" for a frame you edited | The planner gives the same error for an unreachable pose and for one where the arm or camera would collide, for example the wrist against the printer's front rail or the gripper
against one of its towers. Move the frame or check clearances. |
| The image display stays empty | Nothing has captured yet; trigger a capture ("Look through the camera"). Check the GUI is on the cluster's partition (`GZ_PARTITION=intrinsic_sim`). |

## Changing the printer distance, camera offset or target

Set them in `configs/rebot/cell_params.yaml`, or with flags, and apply them to the
running cell. No rebuild is needed. Any target but the default part needs a deploy
with `--//:test_parts` (without it, pass `--no_test_parts`).

```bash
bazel run //research/tools:configure_cell -- --out /tmp/cell \
  --printer_distance 0.62 --camera_offset 0.09 -0.024 0.10 --target test_benchy
bazel run //tools/world:apply_scene_updates -- --address=localhost:17080 \
  --files /tmp/cell/cell.updates.pbtxt --reset_sim
bash /tmp/cell/register.sh   # optional: omts_app registers the target itself
bazel run //src:omts_app -- --address=localhost:17080 \
  --config=/tmp/cell/app_config.yaml --num_cycles=1
```

With `--apply`, the whole change is made on the running cell by the
`ai.omts.configure_cell` skill (`skills/cell/`), in one update: the printer, the
camera mount, the view (so the camera sees the bed as before), A's frames, the
part on the bed and the parked parts. It also brings Gazebo to that world, and
refuses a cluster that is not simulated, since it rewrites the belief world.
Nothing is written but `app_config.yaml`, and there is no `apply_scene_updates`
or `register.sh` step:

```bash
bazel run //research/tools:configure_cell -- --out /tmp/cell --apply \
  --printer_distance 0.62 --camera_offset 0.09 -0.024 0.10
bazel run //src:omts_app -- --address=localhost:17080 \
  --config=/tmp/cell/app_config.yaml --num_cycles=1
```

The outfeed line (`research/HANDOFF.md`, section 5e) is part of the same call. The
cycle releases the part at its first spot instead of setting it down at A and
returning it to the bed. `outfeed` in `configs/rebot/cell_params.yaml` picks the
layout, `line` (axis-aligned spots along x) or `arc` (spots on a circle around the
robot, each turned with its bearing), and the count; flags override it:

```bash
bazel run //research/tools:configure_cell -- --out /tmp/cell --apply \
  --outfeed_layout arc --outfeed_count 5
```

A cycle releases at one spot: `omts_app --outfeed_spot=K` picks it (from 0). To fill
the line, put the next part on the bed without moving the ones already in the line
(`configure_cell --keep_parked`), then start the operation for the next spot; parts
must be at least 25 mm tall. `research/tools:fill_outfeed` does the loop and stops at
the first failure:

```bash
bazel run //research/tools:fill_outfeed -- --reset --outfeed_layout arc
```

The checks run first, on the host. `app_config.yaml` is still a file because the
tree's part and return area are fixed when `omts_app` builds it.

It refuses values that fail its checks (`--force` writes them anyway). The limits
are in `HANDOFF.md`, section 5d: printer 0.44 to 0.76 m; camera x 0.07 to 0.13, y
-0.044 to -0.004, z 0.076 or more. `--register_all` writes `register.sh` for every
target, so that switching later needs nothing else. New targets go in
`configs/rebot/targets.yaml`; the file's header lists the steps.
