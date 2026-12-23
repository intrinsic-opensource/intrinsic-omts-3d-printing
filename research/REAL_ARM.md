# The real reBot B601-RS in `//:rebot_solution`

How the reBot cell drives the real Seeed reBot B601-RS: the actuator_chain ICON
hardware module from `strang_prototype_icon` in place of the simulated device,
the wrist RealSense D415, and the real Core One door with the design G handle.
Simulation stays the default; the real build is opt-in
(`--config=rebot_real`). The cell plan stays in `research/HANDOFF.md`
(section 5g points here). Every step that moves the arm needs someone at the
E-stop.

## 1. Status

| Step | State | Demo |
| --- | --- | --- |
| 0. The library | done 2026-12-14 | `actuator_chain` (`open-actuator/strang_prototype`, private) checked out at `../actuator_chain` |
| 1. The module image | done 2026-12-15 | `//hardware_modules/actuator_chain:ac_icon_hwm_image` builds on OMTS's Core pin; strang's sources copied unchanged from `95cb741` |
| 2. The model matches the arm | done 2026-12-15 | the simulated arm moves `park_left` → `ready` → `home` on the regenerated model |
| 3. Real mode behind a flag | done 2026-12-15 | `--//:rebot_hardware=real` deploys the module on the realtime node |
| 4. First power-up | done 2026-12-15 | the real arm jogs and goes home from OMTS's tools |
| 5. The jaws | done 2026-12-15 | `control_gripper --gripper_type=icon_jaws` opens and closes the real jaws |
| 6. The cycle without a camera | done 2026-12-15 without a part; 6b skipped, 6d (the part) replaced by step 7 | `omts_app --stop_after=load` with `known_pose`: pick and release at A |
| 7. The cube found by the D415 | done 2026-12-18 | estimated from `view`, picked from the mockup bed, set down |
| 8. Door opening | done 2026-12-21 (8d skipped) | the door to its 90° stop at speed 0.25 and 0.5, then the pick |
| 9. Door closing | done 2026-12-21 (C3, C4 skipped) | pushed back to 20°, shut by the magnet; open, pick, close in sequence, 3 min 36 s |
| 10. The pick as one tree on the cluster | in simulation 2026-12-22; not yet on the real arm | `omts_app --save_process` stores the known-pose pick; the cluster runs it with no host process ([`REAL_ARM_CLUSTER_PICK.md`](REAL_ARM_CLUSTER_PICK.md)) |
| 11. Door, pick and close as one tree | in simulation 2026-12-22; not yet on the real arm | `cycle.with_door`: open, pick, release at A, close, home, in one stored process ([`CLUSTER_DOOR_CYCLE.md`](CLUSTER_DOOR_CYCLE.md)) |

## 2. Deploy and run

### Build

The module wraps the private `actuator_chain` library: clone it next to this
repository as `actuator_chain`. Without it `MODULE.bazel` resolves an in-repo
stub (`third_party/actuator_chain_stub`): every target analyses, CI included,
and building the module fails with how to build the real one.
`--config=rebot_real` (`.bazelrc`) adds
`--override_module=actuator_chain=../actuator_chain` (relative to where Bazel
runs: run from the repository's root) and `--//:rebot_hardware=real`
(`hardware_modules/actuator_chain/README.md`).

The real build runs ICON at the chain's 200 Hz with an `arm` and a `gripper`
part (`configs/rebot/real_icon_config.textproto`), the module on the realtime
node, no Gazebo instance (the `gzserver` pod still starts), the gripper's
geometry with reversed finger axes, and the `configs/rebot/real_arm/` world
updates (root `BUILD`).

### Deploy

Use `127.0.0.1`: the host's NetBird search domain makes each `localhost`
lookup hang about 15 s, past the deploy tool's 10 s probe.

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

The printer flags give the mockup's lowered bed, the safe-box collision
(section 3) and a closed belief door. `--//:camera=realsense
--//:realsense_driver` mounts the D415 as `realsense_camera` with its driver
as a service (`services/realsense_driver/README.md`); the D415 without the
driver, or the Orbbec with it, fails analysis. `--//:test_parts` adds the
cube; without `--//:perception_models` the estimator's pod crash-loops.
Without the USB-CAN adapter the module reports "CAN interface 'can0': No such
device" and ICON stays down. Deploy the plain solution to go back to sim.

`--//models/printer:layout=real_cell` is this cell in Gazebo, not part of the
real build (`configs/rebot/printer_real_cell.updates.pbtxt` and the real
arm's named configurations). `tools/printer/demo_open_door.sh [target_deg]`
deploys it and runs `open_door_bt` (`STOP_AFTER=locate|approach|swing`).

### Run

```bash
# Open the door (it is closed), pick the cube and drop it at A, close the door.
bazel run //tools/printer:open_door_bt -- --address=127.0.0.1:17080 \
  --config=configs/rebot/app_config_real.yaml --door_is_closed --allow_real
bazel run //src:omts_app -- --address=127.0.0.1:17080 \
  --config=configs/rebot/app_config_real.yaml
bazel run //tools/printer:close_door_bt -- --address=127.0.0.1:17080 \
  --config=configs/rebot/app_config_real.yaml --door_is_open --allow_real
```

* There is no door sensor. On a real deployment `open_door_bt` needs
  `--allow_real --door_is_closed`, `close_door_bt` `--allow_real
  --door_is_open`. Both take `--speed_scale` (over `robot.speed_scale`, 0.25;
  the real runs used 0.5), `--stop_after`, `--no_run` and `--dump`;
  `open_door_bt` also `--target_deg`, `close_door_bt` `--release_deg`.
* `omts_app` has no `--allow_real`. `--simulation_mode=fast_preview` moves
  nothing but leaves its end state in the belief world: sync the joints and
  put the part back after it (`register_pose_estimator` refuses previews).
* `control_door` does not write the belief door on a real deployment: after a
  redeploy with the door open, set it with the world API (printer `[0, 0]`).
* Jog with `//tools/jogging:move_to_joint --robot_name=rebot
  --ignore_is_settled` or `move_to_frame --arm_part_name=rebot
  --ignore_is_settled`: the flag is opt-in, so pass it (section 6).
  `move_to_frame` exits 0 when a move fails: look for "[✓]".

## 3. The cell and calibration

### The arm and its model

`configs/rebot/real_arm/` is one physical arm's calibration; its README lists
each file and how to regenerate `rebot_module_config.textproto`.
`rebot_real.cfg` composes the arm's UIDs, zeros and compliance
(`b601_rs.local.cfg`), the claw window and caliper fit and `rest_pose`
(`b601_rs_claws.local.cfg`), the grip profile (`b601_cube.cfg`: grip 0.45 N·m,
firmware cap 0.5 N·m) and the soft gains (`b601_rs_soft.cfg`: kp 100/200/200,
kd 4 on joints 1-3), with `chain.external_torque = false`.

`models/rebot_b601_rs` is generated from Seeed's reBotArmController_ROS2
`ReBot_Arm_RS.urdf` (`7506dc0`), which strang's model follows. The former
reBot-Isaacsim model had every joint axis flipped against the driver. Joints 2
and 3 run 0 to 3.14 (folded at 0), joint6 ±1.57. System limits are the
driver's envelope; application limits keep OMTS's slow speeds (0.5-0.75 rad/s,
3 rad/s², jerk 360). At rest link5's collision mesh is 2 mm from link2's, so
that pair is not checked; a pose 4.9 mm clear in the model touched the joint2
housing, so keep test poses 50 mm clear.

### Joint zeros, home and compliance

* **Zeros** (2026-12-16, `joint.N.offset_rad`, in software): set at rest with a
  level reading 0 on the upper arm, forearm and gripper and joint1 squared by
  hand (the model's zero, and Seeed's method); joint6 then from the D415's
  image of a mat squared with the base. Offsets: joint1 0.0420, joint2
  -0.0052, joint5 0.0228, joint6 -0.0447 rad (the chain counts from 0).
  joint6 reads +0.036 when the arm goes limp at rest: read the encoders, not
  "rest = 0", when the camera's pose at rest matters.
* **Home** (`real_arm/named_configurations.updates.pbtxt`): `home` and
  `park_left` are (-1.5708, 0.05, 0, 0, 0, 0), `front` (0, 0.05, 0, 0, 0, 0).
  The shoulder's stop is at about +0.021: commanded 0, joint2 pressed into it
  with about 4.6 N·m; at 0.05 it holds under 1 N·m. Home is turned left to
  stay clear of the printer, and the module's `rest_pose` is the same pose.
* **Compliance** (2026-12-17): the RobStride encoders sit before the gearbox.
  Loaded, the fingertip sat 7.5-12.7 mm below the model while the encoders read
  the command within 1 mrad. Fitted over 15 caliper readings, real angle =
  encoder - c × the gravity model's torque, c 3.3 mrad/N·m on joint2 and 2.1
  on joint3 (rms 1.6 mm, about 10 mm without). The chain applies it
  (`joint.N.compliance_rad_per_nm`, actuator_chain `31158ed`), so ICON, the
  planner and the belief world see the real angle. The D415 and its mount are
  in the last link (`joint.5.mass` 1.00 kg, `com` 0.010 0 0.0585). Checks:
  flange to fingertips 166 mm (model 166.2), fingertip at home 204 mm above
  the table (205.3), shoulder axis 144 mm up (145).
* **Shoulder load:** the RS06's stall protection limits reach. A held joint
  keeps 8 N·m indefinitely, 11 N·m about 200 s cold, 17 N·m 15 s, 20 N·m 11 s
  (actuator_chain `docs/reference/robstride_overload_ratings.md`); past it
  joint2 faults (0x10, 0x12, 0x14000 seen). A grasp on the bed needs about
  8 N·m at 500 mm from the base axis, 10 at 555, 14 at 680: keep grasps within
  500 mm, never park stretched poses. Motor temperatures show only with the
  solution stopped (`chain_cli monitor`).

### The printer

* **Pose** (`real_arm/printer.updates.pbtxt`, tape, 2026-12-18): front face
  250 mm ahead of the base, its centre 350 mm to the left, facing the robot's
  right: origin (0.4565, 0.35), yaw +90°. Chosen so the door at 90° clears the
  base by 12 cm, a view sees the whole bed under the front crossbar, and a
  grasp at the bed's front edge loads the shoulder about 10.7 N·m.
* **Bed:** 43.4 mm below the Core One's (`bed=mockup`). The D415 reads it
  90-99 mm above the table, depending on the view; `vision.min_safe_z` 0.09.
* **Safe box** (`collision=safe_box`): the base link collides as an enclosure
  (below, above, sides, behind; front open) around a box drawn in RViz, in the
  printer's frame x -123.5..137.6, y -127.5..206.5, z 100..381 mm
  (`models/printer/safe_box.json`; `bazel run
  //research/tools:safe_box_collision` writes `safe_box_collision.xml`). The
  front dial's box stays. The detailed 13 boxes refused every grasp.
* **Door** (by hand, 2026-12-18; `src/core/door.py`): the hinge pin 283 mm
  across the door from the marker's centre (mesh 276.9), 32 mm behind the
  marker's face (40.7); the marker's centre 476 mm above the printer's bottom
  (479.7); the handle matches its CAD. The pin moves to (0.18005, 0.2137,
  0.27531) in the printer (`DOOR_SHIFT` (-0.00605, -0.0087)); pane, handle and
  marker stay. The hinge runs 0-90° (`q = π/2 - angle`, closed at 1.5708),
  which removes the past-136.3° wall overlap. The real hinge holds the door at
  90°; a weak magnet holds it shut and shuts it from anywhere in 20-40°.
* **A** (`real_arm/a_frames.updates.pbtxt`): the part is let go in the air and
  falls to the table. `place_vise` at (0.12, 0.30, 0.13), the approach 60°
  from vertical, away from the base; `pre_place_vise` 5 cm back along it,
  `machine_approach` 10 cm above that. The gripper is 68 mm in front of the
  printer's face and 236 mm from the open door.

### The D415

Serial `002422064312` (`941323023034` is the USB descriptor's), on the realtime
node's USB 3 port, where its driver pod runs (a USB 2 extender failed). The
driver bundle (about 3 GB) is built with podman on the GPU node.

* **Mount** (`real_arm/realsense_mount.updates.pbtxt`, from the mount's STL and
  the D400 datasheet 337029-017): the colour lens at (95.7, -35.2, 50.8) mm on
  the flange, the optical axis 30° below the tool axis, no yaw or roll; tape
  agrees within 1.2 mm and 0.7°. No hand-eye calibration.
* **Depth:** at 1280 x 720 nothing under 0.39 m, poor coverage below 0.5 m. A
  wall at 70 cm reads 698.6-700.3 mm.
* **`view`** (`real_arm/view.updates.pbtxt`): joints (-1.595, 1.386, 1.634,
  -1.300, -1.207, -1.022). 12° off square to the printer (square is past
  joint4's -1.40 limit; 0.10 rad from it here), the optical axis 48° down, the
  lens on the printer's centreline 0.50 m from the bed's centre, all four bed
  corners in view, every ray 3 cm under the crossbar. Shoulder about -3.8 N·m.

## 4. Door: open and close

`src/behaviors/open_door.py` builds both trees from installed skills, with the
door section of `configs/rebot/app_config_real.yaml`. It differs from the sim
section (`app_config.yaml`, for the `real_cell` layout) only in
`camera_name: realsense_camera`, `fallback_deg: []`, `close_width_m: 0.010`
and `home_joint_configuration: home`.

### Opening (`open_door_bt`)

1. Open the jaws to 50 mm (`door.open_width_m`): 17 mm a side around the
   16 mm bar, short of the stock handle's rail (reached from about 88 mm).
2. Look from `look_joints` (0.6554, 0.1284, 1.5244, -1.1573, 0.9682, -0.3725;
   the D415 0.30 m from the marker at 25°) or two fallbacks, detect marker id 1
   (74 mm), write the printer pose, generate the arc frames. Look and home
   moves use ANY: JOINT moves are never routed around anything.
3. Approach in one blended JOINT move through the grasp backed off 45, 30 and
   15 mm along tool Z: at the grasp joint1 and joint5 are nearly collinear (the
   wrist over the base axis), and LINEAR's IK jumps between solutions.
4. Close to 10 mm: the jaws stall on the bar and grip at 0.45 N·m (about 25 N).
5. Swing to 90° (36 waypoints, RADIAL, no fallbacks) if
   `ai.intrinsic.preplan_motion` plans it. `end_angle_to_radius_deg: -87` ends
   the grip's turn square to the door: uncapped, the gripper's body (its
   184 mm jaw rail) meets the stock handle's rail from about 82°; capped, it
   stays 29 mm clear offline, also with the printer 3 cm and 3° off.
6. Release, back off along tool -Z, go `home`, on success and failure alike.

`--stop_after=locate|approach` ends early and goes home. `door.markers` has
the marker 8.5 mm nearer the front than the CAD (y 0.2542): the locates put
the printer 8.5-8.7 mm closer than the tape pose, for an unknown reason.

On the arm: 99 s at speed 0.25, 59-60 s at 0.5, the bar held 20-23 s; joint1
within 2.0 N·m, joint5 1.5, joint2/3 up to 12/10 N·m (gravity). The wrist flip
near 40° of swing ran under 0.27 rad/s.

### Closing (`close_door_bt`)

The opening's arc in reverse, from the 90° stop:

1. Open the jaws to 50 mm. Write the belief door 0°, generate the arc frames,
   write it 90°: the frames are the opening's. The printer is not located (at
   90° the marker faces sideways); its belief pose is used.
2. Move to `door_arc_retreat` (ANY), approach `door_arc_wp_35` (90°) as the
   opening does its grasp, close on the bar.
3. Swing through `wp_34` .. `wp_07` (87.5° to `door.close_release_deg`, 20°)
   in one blended JOINT move, only if it preplans.
4. Release, back off, home. The belief door stays at the release angle: the
   magnet shuts the door unseen.

Why 20°: the magnet shuts the door from 20-40°. In Gazebo a release at 0° left
the wrist in the singularity and the retreat failed; at 30° the belief door
blocked the move home. On the arm at speed 0.5: 57 s, the door shut, the
handle stayed on; peak |torque| j1 1.72, j2 10.96, j3 8.95, j4 2.82, j5 1.13,
j6 0.42 N·m; the jaw load up to -22.8 holding the bar (stall about -25).
Gazebo has no magnet: its door stays near 19°.

The simulated unload flow (`tools/printer/unload_printer`,
`research/HANDOFF.md` 5i) closes another way: with
`--//models/printer:hinge=self_closing` (a passive hinge with the measured
0-90° range that shuts the door from about 15°, an assumed torque) it reads
the door's angle from Gazebo (on `--real_arm`, where the opening left it),
writes the opening's arc again from the closed door to that angle, guides the
held bar back along it in about 2° steps, and lets go on the waypoint nearest
6° for the hinge. The real close starts only at the 90° stop, reuses the
opening's own frames (2.5° steps), has no door sensor, and lets go at 20°.

**The door rule:** pull to open; push only to close, only along the closing
arc. Never lift the bar, press the closed door, or touch it after letting go.
The owner accepts that the handle may come off. If it does: release, back
off, home, reattach; then push the pane near its free edge, mount the handle
firmer, or measure the push against the handle's 10-15 N peel estimate.

## 5. Perception

* **Part:** the 40 mm printed cube as `ai.intrinsic.test_cuboid_40x40x40`, with
  its own estimator `ai.omts.test_cuboid_40x40x40_cube_estimator`, registered
  at the start of a run (`vision.registration`; a deploy removes it). SAM 3's
  prompt is "black cube": 0.98 on the bed, where "object on a table" scored
  0.12, under the 0.25 threshold.
* **Cycle** (`omts_app`): register, `view`, close the jaws (a clear view),
  capture, estimate, grasp frames; open to 70 mm, pre-grasp 60 mm back, grasp
  at tilt 55°, close (36 mm; the jaws stop on the cube at about 39.5 mm), lift
  10 cm, A, release, home. At tilt 75° the gripper hits the safe box's floor
  (z 100 mm; the cube's bottom near 89 mm). 79-97 s; joint2 peaks about
  11.4 N·m at the grasp.
* **Hold `view` until the grasp frames are set** (about 12 s):
  `plan_cuboid_grasp` uses the camera's pose when it runs, not at the capture;
  moving home during the estimate put the cube 95 mm low.
* **Accuracy:** repeatable within 0.8 mm; about 7 mm short forward (583 for a
  taped 590 mm), height right. The camera's pose differs between views by
  5-9 mm (the bed read 98.4 and 90.5 mm from two views). In the last hover
  check the jaws were about 4 mm beside the cube's centre. From home the
  estimator once took a dark print in the printer for the cube.
* Switching from `perception_check_solution` can deadlock the rollout (host
  ports 17128/17129): `kubectl delete statefulset -n app-resources
  rs-perception-camera`, then the new camera's pod. A hung estimator (stuck
  after "Extracted depth map"): delete its pod.

## 6. Faults and recovery

* **"Failed to reach tolerance of goal within 2 seconds"** though the arm
  arrived: `move_robot` waits for ICON's `is_settled`, a belief over filtered
  joint velocities, and the B601's velocity feedback wanders at rest.
  `robot.ignore_is_settled: true` and the jog tools' `--ignore_is_settled` end
  each move with its trajectory. The wrist still ends 6-10 mrad short.
* **Jaw faults.** ICON tracks the jaws from its last setpoint;
  `ai.intrinsic.move_gripper_joints` starts from the belief fingers, which ICON
  keeps at the sensed width. The claw rarely sits at its setpoint: 5-6 mm
  inside a held part, up to about 0.6 mm off after a free move (a soft loop
  capped at 0.45 N·m against a 0.3-0.4 N·m breakaway). ICON then chases the
  gap past the jaws' velocity limit (8.94 mm/s per finger; seen up to 9.16),
  its safety action fails the same check, and ICON faults. Since 2026-12-22
  every jaw move goes through `ai.omts.move_icon_jaws`
  (`skills/gripper/move_icon_jaws.py`): ICON's `point_to_point_move` from its
  setpoint, then a sensed-width check (`may_stop_short` skips it for a close
  onto a part). Before, a jaw cycle (40, then 50 mm) before each tree helped.
* **Jaw stall at the cap:** the jaws stalled opening at 0.5 N·m (at 43 and
  60 mm), and then the claw resisted by hand with the solution stopped; a
  power cycle cleared it. If it recurs, `chain_cli monitor` first. Above 40 mm
  the claw's width line reads high: ICON's 70 mm is about 66-67 mm.
* **ICON faulted:** `inctl icon clear-faults` (twice if needed), then `inctl
  icon enable`. After a power-down the motors answer only once powered.
* **Before planning after a fault, an E-stop, a preview or a hand move:**
  `bazel run //tools/world:sync_joints_from_icon -- --address=127.0.0.1:17080
  --write` sets the belief arm and fingers to ICON's sensed joints (without
  `--write` it prints them).
* **Leaving the door's grasp after a fault:** not a plain move home (refused,
  or through the handle) but the tree's back-off (`build_back_off_grasp_task`)
  or a 6 cm retreat along tool -Z, then home.
* **After a sim deploy or a redeploy,** ICON may stay on the old module (it
  refuses Gazebo's 500 Hz module; or sync fails with `BeginCycle: rebot:
  Timeout after 500 ms` and the module logs "waiting for ICON"): delete the
  `rs-icon-0` pod. Restart `rs-flowstate-ros-bridge-0` for RViz to show a new
  model.
* **The CAN adapter** (PEAK PCAN-USB) can drop off USB when the arm is
  handled: replug (udev brings `can0` up at 1 Mbit/s), restart module and ICON.
  An E-stop shows as a motor leaving its run mode and the module `kFaulted`.
* **Home failed to plan in 4 ms** from a pre-grasp near the printer (cause
  unconfirmed): leave the printer through `view` first.

## 7. Decisions

| Decision | Why | Date |
| --- | --- | --- |
| Run strang's actuator_chain module, reversing "no driver" | Core has no reBot support (pinned, or `main` at `91a6aa67`) | 2026-12-15 |
| The library is a manual checkout; CI resolves an in-repo stub | private, no CI credentials | 2026-12-15; stub 2026-12-23 |
| Strang's model conventions; the arm's files committed | OMTS's model was mirrored against the driver; the build needs the files | 2026-12-15 |
| `ignore_is_settled` on the real arm only | `is_settled` never converges; up to 5 mm short accepted (owner) | 2026-12-15 |
| Real cycle: pick, release in the air at A, home; no return, no press | the press moved the held part's belief pose, the return read it back | 2026-12-15 |
| Wrist D415 and the 40 mm cube (PR #16 merged in) | the estimator was validated on them | 2026-12-16 |
| Zeros from a level at rest, in software; compliance in the chain | the model's zero; ICON, planner and belief see the real angle | 2026-12-16/17 |
| Safe-box collision for the printer | the detailed boxes refused every grasp | 2026-12-17 |
| Printer at (0.4565, 0.35), yaw 90° | door clears the base, `view` sees the bed, grasps within the shoulder's rating | 2026-12-18 |
| Door target 90°, no fallbacks; the shared model's hinge 0-90° | the real hinge's stable stop; sim and real agree | 2026-12-18 |
| `home` turned left, `rest_pose` the same | the old home was 5.2 cm from the printer | 2026-12-18 |
| Speed scale on every `move_robot`; door close width 10 mm | slow first pulls; the jaws grip at their cap | 2026-12-18 |
| Gazebo (`real_cell`) first; approach through points, look and home with ANY | catch failures off the arm; the joint1/joint5 singularity at the grasp | 2026-12-18 |
| Door open width 50 mm; grip turn ends square (`-87`); no square grasp | jaws and body reach the stock rail near 90°; a square grasp cannot follow the swing | 2026-12-21 |
| Grasp tilt 55° | at 75° the gripper hits the safe box's floor | 2026-12-21 |
| Close by the same grasp in reverse; release at 20° | owner's call; the magnet works from 20-40°, 0° and 30° fail in sim | 2026-12-21 |
| Every jaw move through `move_icon_jaws` | belief finger writes are overwritten within 0.2 s | 2026-12-22 |

### The pick and the door cycle on the cluster (steps 10, 11)

Steps 10 and 11 replace the host tools with one tree that `omts_app` builds
and stores (`--save_process`). What they add, all by config and all verified in
simulation only:

* `robot.sync_joints`: the tree's first node, `ai.omts.sync_joints_from_icon`,
  writes ICON's sensed joints to the belief world (a known start after an
  E-stop or a hand move; the same code as `tools/world:sync_joints_from_icon`).
* `gripper.hold_min_width_m` / `hold_max_width_m`: after the close,
  `ai.omts.check_icon_jaws` checks the jaws stopped on the part.
* `vision.target_limits`: `plan_cuboid_grasp` refuses a part outside the arm's
  workspace, reach or upright (status 2104); `vision.estimate_timeout_s` turns
  a hung estimate into the perception retry.
* `grasp.preplan` plans the whole pick before the arm leaves the view;
  `grasp.back_out_on_failure` backs out to the view when it fails partway.
* `cycle.with_door` opens the door before the cycles and closes it after them,
  with the `door` section's trees; `door.rest_after_open_deg` and
  `rest_after_close_deg` set where the hinge leaves the belief door. It refuses
  a cycle stopped at `pick` or `unload` (the part still in the gripper).

Each stored run in simulation needs the closed door applied with `--reset_sim`
first ([`CLUSTER_DOOR_CYCLE.md`](CLUSTER_DOOR_CYCLE.md#2-the-simulation-setup)).

## 8. Open items

* Steps 10 and 11 on the real arm. A stored process keeps the part pose read
  when the tree was built (`known_pose`); on the real arm the pose comes from
  the D415 at run time.
* The real config's post-grasp lift (`cycle.post_grasp_lift_meters` 0.10)
  does not plan in the simulated real-cell layout: with 0.10 or 0.05 m the
  known-pose door cycle's pick preplan finds no collision-free IK (link3 or
  link4 against the printer's base, 2026-12-23). The sim config retracts to the
  pre-grasp instead, and passes. Check the lift on the real cell before relying
  on it.
* The closing sequence on the arm without jaw cycles since the jaw fix (the
  fix was checked at rest with the cube in the jaws: three cycles, no fault).
* When the jaws stall short, the jaw skill should back off to the sensed width.
* The swing's first waypoints are marginal for IK at some placements (one
  located pose had no IK at 5°); joint1/joint5 zigzag near the grasp.
* The swing is checked against the moving door only offline. The marker's 8.5 mm offset is unexplained; since the handle was refitted
  the locate reads 5.6 mm and 1.2° off in y and yaw.
* The estimator's 7 mm forward error and the 5-9 mm camera pose spread between
  views; hand-eye calibration if grasps need better. 848 x 480 depth untested.
* `CaptureData.world_t_camera` into `plan_cuboid_grasp`, to move meanwhile.
* joint2 is over 10 N·m for 12-13 s per open-and-pick sequence: within the
  ratings, but it adds up.
* CI access to the library; the library's `setup_can.sh` vcan fix upstream.
  Later: the Orbbec, force sensing (an `ft` part), the Jetson.

## Appendix: run log

| Date | Run | Outcome | Recorded in |
| --- | --- | --- | --- |
| 2026-12-15 | real build, no adapter | `kFatallyFaulted` (no `can0`), as expected | `e05292b` |
| 2026-12-15 | power-up, joint1 jogs | UIDs match; 3 of 7 moves fail settling | `121cce2` |
| 2026-12-15 | jaws; round trips with `ignore_is_settled` | 70.1 ↔ 35.8 mm; 7 of 7 moves | `e035dc0` |
| 2026-12-15 | cycles 1-2, no part | both E-stopped (A by the bench E-stop; release under the table) | `9b61857` |
| 2026-12-15 | cycles 3-4 | 3 pass, 32 s; 4 (bed 37 mm lower) jaw open at A faulted ICON | `5c75ddb` |
| 2026-12-16 | cube from home | 5 estimates within 0.8 mm | `ef5e6d2` |
| 2026-12-16 | hovers over the estimate | 21 mm, then 7-8 mm side miss; joint2 0x10 holding | `91a562b` |
| 2026-12-17 | hover, sag | 17.5 mm low; joint2 0x14000 holding | `b2aab64` |
| 2026-12-17 | grasp on the mat; on a box; on the bed | pass; pass; refused by the planner | `cca78d6` |
| 2026-12-18 | grasp near the bed's centre; full cycles, 2 placements | joint2 0x12 after 40 s over 11 N·m; pass, then home failed to plan | `895a04d` |
| 2026-12-21 | locate (8c) ×2, 12° pull (8e) | 8.5-8.7 mm off the tape; pass | `8adf0c3` |
| 2026-12-21 | 90° (8f) ×6, speed 0.25 | 1 no IK; 2 handle off; 4, 5 jaw fault; 3, 6 pass | `8adf0c3` |
| 2026-12-21 | 90° ×2, speed 0.5 | pass, 59-60 s | `8adf0c3` |
| 2026-12-21 | pick, door open, ×4 | 1 moved during estimate; 2 jaw stall; 3, 4 pass | `7bd9937` |
| 2026-12-21 | door then pick ×2 | pass, 2 min 22 s | `8d31437` |
| 2026-12-21 | close (C5) | pass, 57 s | `ccef5ca` |
| 2026-12-21 | open, pick, close (C6) ×4 | 1, 4 jaw fault; 3 jaw stall; 2 pass, 3 min 36 s | `ccef5ca` |
| 2026-12-22 | jaw repro, cube held | old path faults; `move_icon_jaws` ×3, no fault | `086bb08` |
