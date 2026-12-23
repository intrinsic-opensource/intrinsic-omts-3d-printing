# Real arm handoff: the reBot B601-RS on hardware in `//:rebot_solution`

Plan for driving the real Seeed reBot B601-RS from OMTS's reBot cell, with the
actuator_chain ICON hardware module from `strang_prototype_icon` (the
`icon_teleop` repository) in place of the simulation-only device. Status
(2026-12-22): steps 0 to 5 are done (the module image builds in OMTS, the
model matches the real arm, real mode is behind `--//:rebot_hardware=real`,
the arm enables, jogs and goes home, and the jaws move through ICON). Step 6
runs the OMTS cycle on the real arm without a camera. On the real arm the
wrist D415 finds the cube and the arm picks it (step 7), opens the printer
door to its 90 deg stop (step 8) and guides it closed (step 9); each step
lists what is still open. The cell plan stays in `HANDOFF.md` (section 5g
points here).

**Goal.** `//:rebot_solution` drives the real arm through ICON and runs
`omts_app`'s cycle on it. Simulation stays the default and keeps working, the
`omts` and `lab_bb_01` cells keep building, and the solution stays on this
repository's Intrinsic Core pin (`20261022.0`, `MODULE.bazel`).

**Decision this reverses.** `HANDOFF.md` section 3.1 says this project does not
write or validate a driver and waits for Intrinsic Core's reBot support. Neither
the pinned Core nor Core's `main` (checked 2026-12-14 at `91a6aa67`) has one.
`strang_prototype_icon` has a working module: teleop has run on the real arm, and
its cube pick-and-place without perception has run in simulation (its
`research/cube_pick_place/HANDOFF.md`, 2026-12-09; the real-arm steps there are
not run yet). Adopting it is recorded in `HANDOFF.md` section 3.1 (2026-12-15).

## 1. What exists

| Piece | Where |
| --- | --- |
| Hardware module binary and image (one image, any chain) | `strang_prototype_icon/hardware_modules/actuator_chain/` (`hwm_main.cpp`, `realtime_cores.hpp`, `hardware_module_image`) |
| The chain library the module wraps (CAN transport, RobStride motors, gripper mapping, gravity model) | `actuator_chain`, the repository `open-actuator/strang_prototype`, checked out next to `strang_prototype_icon` |
| Device packaging (service manifest with `host_network`, `SYS_NICE`, `IPC_LOCK`, `requires_rtpc_node`) | `strang_prototype_icon/bazel/devices.bzl`, `devices/b601_rs/` |
| The real cell without a leader arm | `b601_real_solo` (`bazel/cells.bzl`), its files in `bench/b601_real_solo/` |
| This arm's own files: motor UIDs, claw window and caliper fit | `bench/library/*.local.cfg` |
| The arm's geometry and measured limits | `strang_prototype_icon/models/b601_rs/` |
| Host setup for real mode: realtime node, CAN, site layer | `strang_prototype_icon/docs/SETUP.md` section 7 |

The cluster side is ready (2026-12-14):

* **Realtime node.** The realtime node runs PREEMPT_RT with CPU 1 isolated
  (`isolcpus=managed_irq,domain,1`, `rcu_nocbs=1`), TuneD's
  `intrinsic-realtime` profile, and the `intrinsic.ai/node-role=rtpc` label.
  ICON and the module take their realtime core from `rcu_nocbs` when their
  configs don't set one. `cyclictest` on CPU 1 at 1 kHz under load: 32 µs worst
  case over 5 minutes.
* **Two nodes.** The GPU node joined over the wired link. It is
  tainted, so only pods that request a GPU land there. Real mode pins ICON and
  the module to the `rtpc` node.
* **Not yet:** a USB-CAN adapter (no `can0`), or the library's udev rule that
  brings `can0` up at the right bitrate.

## 2. Findings that shape the plan

1. **The library is private.** `open-actuator/strang_prototype` needs
   credentials to fetch. The module is a thin main around the library, so
   nothing builds without it. The cluster host has a checkout since 2026-12-14
   (step 0); CI doesn't.
2. **OMTS's reBot model is mirrored against the arm's driver.** The joint
   origins in `models/rebot_b601_rs/rebot_b601_rs.sdf` match the chain config's
   `joint.N.frame`, but every axis has the opposite sign, and the limits
   disagree:

   | Joint | OMTS axis | Driver axis | OMTS limits (rad) | Driver limits (rad) |
   | --- | --- | --- | --- | --- |
   | joint1 | +z | −z | ±2.8 | ±2.53 |
   | joint2 | −z | +z | −3.14 to 0 | 0 to 2.97 |
   | joint3 | +z | −z | −3.14 to 0 | 0 to 3.14 |
   | joint4 | +z | −z | −1.79 to 1.69 | −1.40 to 1.57 |
   | joint5 | +z | −z | ±1.57 | ±1.57 |
   | joint6 | +z | −z | ±3.14 | ±1.57 |

   OMTS's model comes from Seeed's reBot-Isaacsim URDF, strang's from Seeed's
   reBotArmController_ROS2. **With OMTS's current model, every joint of the
   real arm would move the wrong way.** The model has to be fixed before
   anything moves.
3. **The gripper is a different interface.** OMTS has a separate pinch-gripper
   device driven by GPIO signals, which only Gazebo provides. On the real arm,
   the jaws are the seventh RobStride motor on the same CAN bus, exposed as an
   ICON `gripper` arm part commanded by width. ICON also refuses a module
   interface that no part uses, so the real ICON config needs the `gripper`
   part even before OMTS commands it.
4. **The Core versions differ.** strang builds against `20260922.0`, OMTS against
   `20261022.0`. The hardware module API and the `icon_shared_memory` pin may
   need changes.
5. ~~**The perception deploy is failing** (2026-12-14): the deploy's 10-second check
   of the AssetArtifacts service times out, although the service answers
   directly in about 0.01 s.~~ Found 2026-12-15: DNS, not the service; deploy
   with `--address=127.0.0.1:17080` (step 2).

## 3. Steps

One demo at the end of each. Every step with the real arm needs someone at the
arm with the E-stop.

### Step 0: Access to the library (done 2026-12-14)

`actuator_chain` is cloned in a sibling checkout (`main`, `561eb56`, the same
as `origin/main` on 2026-12-14), next to a checkout of `strang_prototype_icon` where strang
expects it. It has `config/b601_rs.cfg`, the grip profiles
(`config/grip/`) and the external torque residual the real cell's config uses.
`intrinsic-core` doesn't depend on `icon_shared_memory`, so the library's pin of
it adds a module rather than conflicting with one.

strang's `MODULE.bazel` and its site configs
(`bench/b601_real_solo/b601_rs.cfg`) reach the library as `../actuator_chain`.
OMTS is a sibling checkout too, so step 1 uses `local_path_override` to
`../actuator_chain`. Decided 2026-12-15: the library stays a dependency on a
manual checkout for now, cloned next to this repository by hand. CI runs
analysis on `//...` and has no checkout, so the root `MODULE.bazel` points
`actuator_chain` at an in-repo stub (`third_party/actuator_chain_stub`, since
2026-12-23): it resolves and analyses, and only building the module fails, with
how to build the real one. `--config=rebot_real` (`.bazelrc`) overrides the
module with `../actuator_chain` (`--override_module`, which takes precedence
over the root's `local_path_override`; relative to the directory Bazel runs
in, so run from the repository's root) and sets `--//:rebot_hardware=real`.

*Demo (in step 1):* `bazel fetch @actuator_chain`.

### Step 1: The module image builds inside OMTS (done 2026-12-15)

`//hardware_modules/actuator_chain:ac_icon_hwm_image` and its `.tar` build on
`20261022.0` in 33 s (177 actions). The repo-wide analysis passes (475 targets),
as do all 37 test targets, `realtime_cores_test` included, and `tools/lint.sh`.
What was learned:

* **No source change was needed.** strang's four files are copied unchanged
  from `95cb741` (`hardware_modules/actuator_chain/README.md`).
* **strang's `icon_shared_memory_libcxx_experimental.patch` isn't needed.** It
  makes `std::jthread` available under LLVM 19's libc++, and OMTS's newer
  hermetic LLVM toolchain already has it.
* **The base image is Core's recipe.** Core's C++ base image is private to Core,
  so `BUILD` rebuilds it from Core's pinned `@distroless_base` and
  `dumb-init` instead of adding strang's own `distroless/cc` pull.
* **CI couldn't resolve the modules.** `MODULE.bazel` pointed at
  `../actuator_chain` with `local_path_override`, a manual checkout (decided
  2026-12-15; open question 1). Since 2026-12-23 it points at an in-repo stub
  and `--config=rebot_real` selects the checkout (above).

What was planned:

* `MODULE.bazel`: add `actuator_chain` and `icon_shared_memory` at the commit the
  library pins, with strang's `icon_shared_memory_libcxx_experimental.patch`,
  and the distroless base image (`rules_oci` pull).
* Copy `hardware_modules/actuator_chain/` from strang: `hwm_main.cpp`,
  `realtime_cores.hpp` and its test, the base image and `hardware_module_image`.
  strang is MIT: keep its notice next to the files.
* Fix whatever `20261022.0` breaks.

*Demo:* `bazel build //hardware_modules/actuator_chain:ac_icon_hwm_image`,
`bazel test //hardware_modules/...`, `bazel build --nobuild //...`, and the
`omts` and `lab_bb_01` cells still build.

### Step 2: The model matches the real arm (done 2026-12-15)

Before anything moves, give `rebot_b601_rs` the real arm's conventions: axes,
zero pose and limits, adopting strang's `models/b601_rs` (decided 2026-12-15).

What was done:

* **The arm is regenerated from the URDF strang's model follows**, Seeed's
  reBotArmController_ROS2 `ReBot_Arm_RS.urdf` at `7506dc0`, with the
  generator's usual flags (`models/rebot_b601_rs/README.md`). It differs from
  the old reBot-Isaacsim URDF only in what matters here: every joint axis is
  flipped, joint2 and joint3 run 0 to 3.14 (folded at 0), the inertia tensors
  and link5's centre of mass match strang's. Joint origins, masses and meshes
  are the same (per-link mesh bounds within 3 mm), so OMTS's coloured meshes
  stay. Strang's own SDF moves some mass between links; this one keeps the
  URDF's, which the driver's gravity model also uses.
* **Limits** (`rebot_b601_rs_limits.updates.pbtxt`): system limits are the
  driver's envelope from strang's generated `b601_rs_limits.pbtxt`.
  Application limits have the same positions but keep OMTS's slow speeds
  (0.5–0.75 rad/s, 3 rad/s²), with jerk 360 and strang's effort caps; OMTS's
  old application jerk (4000) was above the arm's system jerk (400).
* **Joint-space values change sign; Cartesian frames don't.** The plan expected
  `view`, the grasp tilt and the frames at A to move; they are poses, not joint
  angles, and stay. What changed: `home` is the real rest (every joint 0,
  was −0.05 on joint2 and joint3), `park_left` turns `joint1` to −1.5708, `ready`
  negates its joints, and the cell's start pose in
  `configs/rebot/scene.updates.pbtxt` follows `park_left`.
* **Self-collision at the rest.** Folded at 0, link5's collision mesh is 2 mm
  from link2's (sampled; 10 mm at 0.05 rad, 85 mm at 0.4). Strang's rule that
  doesn't check that pair is adopted (`rebot_b601_rs_collisions.updates.pbtxt`).
* **`research/tools/kin.py`** has the new axes and the application limits.
* **Checks:** `configure_cell` passes with the committed cell; the committed
  `view` reaches (margin 0.65 rad); A at radius 0.55 m reaches with ≥ 0.15 rad
  (at 0.45 m it no longer does: joint6 is now ±1.57, was ±3.14); the 75° bed
  grasps keep ≥ 0.66 rad. `bazel build --nobuild //...`, all 37 test targets
  and lint pass.

* **Simulation check (2026-12-15).** `//:rebot_solution` deployed without
  perception models (`-- --address=127.0.0.1:17080`; the pose estimator pod
  stays Pending, as expected). After `apply_scene_updates --files --reset_sim`
  the simulated arm moved `park_left` → `ready` → `home` → `park_left` with
  `//tools/jogging:move_to_joint`. Every motion planned and executed, and the
  world reports the new named configurations.
* **Deploy fix: use `127.0.0.1`, not `localhost`.** The earlier deploy
  failures ("AssetArtifacts is unavailable: DeadlineExceeded") came from DNS
  rather than the model files. gRPC's resolver looks `localhost` up with the
  host's search domains, and the NetBird search domain
  (`netbird.selfhosted`, no nameserver answering) hangs each lookup for about
  15 s, beyond the deploy tool's 10 s probe. With `--address=127.0.0.1:17080`
  the deploy goes through. Fixing the NetBird DNS (or dropping its search
  domain) would make `localhost` work again.

*Demo (done):* the simulated arm moves through `park_left`, `ready` and
`home` on the corrected model. A full `omts_app` cycle on it waits for
perception (now deployable with the `127.0.0.1` fix) or step 6's known-pose
infeed.

### Step 3: Real mode for the device, behind a flag (done 2026-12-15)

What was done:

* **The flag** `--//:rebot_hardware=real` (root `BUILD`; default `sim`)
  selects, in `//:rebot_solution`:
  * `default_operation_mode = "real"`;
  * ICON at 200 Hz, the chain's period (`configs/rebot/real_icon_config.textproto`):
    an `arm` part and a `gripper` part (joint 7 as two fingers, bound to the
    `gripper` object), no force-torque part, after strang's b601_real_solo
    cell. `allow_non_real_time_inverse_kinematics` stays off;
  * no Gazebo, and the gripper's geometry alone
    (`rebot_b601_rs_gripper_scene_object`, instance `gripper`) instead of the
    simulated gripper device.
* **The device** `ai.intrinsic.rebot_b601_rs` takes, in the real build, the
  actuator_chain image as its real-mode image, with `requires_rtpc_node`,
  `host_network`, `SYS_NICE` and `IPC_LOCK` (intrinsic-core's
  `hardware_module_manifest`), and this arm's module config as its default.
  The sim image stays Gazebo's stub, and the sim build doesn't reference the
  actuator_chain image, so it builds without the library checkout.
* **This arm's files are committed** in `configs/rebot/real_arm/`, with a README
  saying they belong to one arm: its motor UIDs and claw calibration (copied
  from strang's `bench/`), the cube grip cap and the soft gains, composed in
  `rebot_real.cfg`. `rebot_module_config.textproto` is generated from it with
  the library's `gen_default_config.py`; it matches strang's b601_real_solo
  module config key for key except `chain.external_torque = false`.
* **Checks:** `bazel build --nobuild //...` in both modes, the real solution
  builds, all 37 test targets and lint pass.

*Demo (done, no adapter plugged in):* deployed with
`--//:rebot_hardware=real -- --address=127.0.0.1:17080`. `rs-rebot-0` runs
the actuator_chain image on the realtime node with host networking and logs
`'rebot' on can0, 7 joint(s), chain period 5000000 ns, clock drive ... realtime,
reality`, then `Prepare failed: CAN interface 'can0': No such device` and goes
to `kFatallyFaulted`; the pod stays Running with no restarts. ICON loads both
parts and shuts its main loop down with that fault. The sim build was deployed
again afterwards.

Learned:

* The app chart's `gzserver` pod still starts in real mode; only the
  `gazebo_simulator` instance is gone.
* The real build still has the Orbbec camera's real driver, which finds no
  camera; perception on the real cell is later work.
* The `gripper` part binds to OMTS's gripper object, whose finger joints run 0
  to 0.05 m, while the module reports each finger at −width / 2 (−0.053 to 0).
  Step 5 has to reconcile them before the gripper is commanded.
* The model's system limits allow −0.05 rad on joints 2 and 3; the chain's
  window starts at 0 there. The module clamps, but step 4 should check what
  ICON does at the rest pose.

### Step 4: First power-up (done 2026-12-15, wrist settling open)

Plan: plug in the USB-CAN adapter and install the library's udev rule for
`can0` (sudo; strang `docs/SETUP.md` section 7.2); deploy and check that all
seven motor UIDs match, the joint states read sensibly against the corrected
model, and ICON enables with no overruns; then the smallest moves with the
jogging tools, one joint a few degrees, then `home`.

*Demo:* the real arm jogs and goes to `home` from OMTS's tools.

What was done (someone at the E-stop throughout):

* **CAN.** The adapter is a PEAK PCAN-USB (`peak_usb`, 8 MHz clock). The udev
  rule and `ac-setup-can` are installed. On every plug-in the script failed
  (`RTNETLINK answers: Invalid argument`): its vcan check, "CAN type and no
  `bitrate` in the link details", also matches a real adapter whose bit timing
  isn't set yet, so it only ran `ip link set can0 up`. Fixed in the library
  checkout (`scripts/setup_can.sh`, uncommitted there, to go upstream): a vcan
  is a CAN interface with no `/sys/class/net/<if>/device`. After a re-plug
  `can0` comes up by itself at 1 Mbit/s (sample point 0.75), `restart-ms 100`,
  `txqueuelen 1000`.
* **Scan and probe** (`chain_cli scan` and `probe` with
  `configs/rebot/real_arm/rebot_real.cfg`; read-only): all seven UIDs match.
  At rest the six arm joints read within 0.032 rad of 0, inside the module's
  rest check (±0.15); the claw reads 3.906 rad (about 70 mm open). The scan's
  model guess says "not rs-06" for joints 1–3 too: a heuristic on whether
  0x7029 can be read, which these motors' firmware apparently allows.
* **Deploy.** Over a sim deployment, ICON reached the old (Gazebo) module
  first, refused it ("ICON 200 Hz, Hardware Module reports 500 Hz") and doesn't
  retry. Deleting the `rs-icon-0` pod fixed it; expect this on every switch
  from a sim deploy to a real one. Then the module goes to `kMotionEnabled`,
  ICON auto-enables and both parts hold in their safety action (a slight hum),
  with no overruns, about 1400 CAN frames/s each way (7 motors at 200 Hz) and
  no bus errors.
* **Jogs** (`move_to_joint --joints`, application limits): joint1 by +0.05 rad
  (reached, too small to see), to 0.35 rad, then three round trips between
  0.05 and 0.35. Sampled from the world at about 30 Hz: about 0.9 s per move,
  overshoot at most 0.4 mrad, end positions repeat to 0.1 mrad (0.0493 and
  0.3488), other joints within 0.006 rad. The operator saw clean moves with
  consistent angles and no visible overshoot.
* **`move_to_joint --joints` never worked:** the SDK converts only its
  `JointConfiguration` to the skill's `JointVec`, not a list. Fixed in
  `Robot.build_move_joint_task` (`src/hardware/robot.py`), with a unit test.

Open:

* **`move_robot` reports "Failed to reach tolerance of goal within 2 seconds"**
  on two of the five round-trip moves (both returning to 0.05), although the
  arm arrived and stopped there; the end errors were 0.7 mrad on joint1 and up
  to 1.2 mrad on joints 4 and 5. strang's notes report the same kind of
  settling miss (1 move in 31 with the 1 Hz velocity filter). It would make
  `omts_app` cycles fail now and then; find which tolerance trips before
  step 6.
* **`home` shows it is the wrist.** `move_to_joint --name home` from joint1
  0.049: joints 1–4 end within 0.6 mrad of 0, but joints 5 and 6 (RS-00) stop
  9.8 and 5.9 mrad short and the skill reports the same tolerance failure.
  The arm is home within 0.6°, smooth, no overshoot. Likely the wrist's soft
  holding gains against its friction (strang's soft-gain file touches joints
  1–3 only). Fix before step 6: stiffer wrist gains in the chain config, a
  looser `move_robot` goal tolerance for this arm, or what strang tuned.

### Step 5: The gripper on the real arm (done 2026-12-15)

A real-mode branch of OMTS's gripper adapter commands ICON's `gripper` part by
width: open, close to a squeeze width, and check the sensed width, as strang's
cube cycle does. It sits behind the same flag; the Gazebo GPIO path stays for
sim.

*Demo:* open and close the real jaws from OMTS's gripper tool.

What was done (offline, arm off):

* **The finger convention.** OMTS's gripper SDF has each finger at +width / 2
  (0 closed, pads 1 mm off the centre; 0.05 m open, about 100 mm); the module
  reports −width / 2 (−0.0532 to 0, from the claw calibration). Only the sign
  differs. The real build's gripper scene object is the same SDF with both
  finger axes reversed and those limits (a genrule in
  `models/rebot_b601_rs_gripper/BUILD`), plus this arm's finger limits
  (`configs/rebot/real_arm/rebot_gripper_limits.updates.pbtxt`, generated, the
  same as strang's b601_gripper's at 0.75 application speed). The sim gripper
  is unchanged.
* **`IconJawsGripper`** (`src/hardware/gripper.py`, gripper type `icon_jaws`):
  open and close move ICON's gripper part to `open_width_m` and
  `close_width_m`, each finger at −width / 2: first through
  `ai.intrinsic.move_gripper_joints`, since 2026-12-22 through
  `ai.omts.move_icon_jaws` (ICON's point_to_point_move from its own setpoint,
  `REAL_ARM_DOOR_CLOSE.md`), real build only. `//tools/gripper:control_gripper
  --gripper_type=icon_jaws` drives it; defaults open 70 mm, close 36 mm (a
  40 mm part, 2 mm a side inside it).
* Not yet: the sensed-width grasp check (step 6, with a part), and an
  `icon_jaws` gripper section in a real-arm app config (step 6).

The demo, on the real arm (arm powered, E-stop manned):

* Redeployed the real build. The old module pod (still running from step 4)
  had logged joint7 leaving its run mode while the arm was unpowered; the new
  pod came up clean. ICON was restarted (`rs-icon-0`) so it attached to the
  new module, which went to `kMotionEnabled`.
* Before any move the world read each finger at −35.04 mm (70.1 mm), as
  step 4's probe found: the reversed axes are right.
* `control_gripper --gripper_type=icon_jaws`: open (no move, 70.1 mm), close
  with nothing between the jaws (35.8 mm against a 36 mm goal, about 7 s
  including the tool's start-up), open again (70.1 mm). Each action reported
  success; the module logged no faults, and the arm joints did not move.

### Step 6: The OMTS cycle on the real arm, without perception

A known-pose infeed: the part's pose comes from the belief world, as in strang's
cube demo. Either a `known_pose` value for `vision.infeed_mode`, or a one-slot
grid tray for the reBot cell.

*Demo:* `omts_app --num_cycles=1` on the real arm picks the 40 mm part from a
known spot on the bed, sets it down at A, and puts it back.

Split into sub-steps (2026-12-15), each with its own demo:

* **6a. Moves end with their trajectory.** Step 4's tolerance failures are not
  a position tolerance. `move_robot` waits for ICON's `is_settled`
  (`trajectory_execution_utils.cc`), which is a belief over the *filtered
  joint velocities* (`is_settled_criterion.cc`: cost 1e4·|v|², plus a
  term while the trajectory runs); position error does not enter it. ICON
  filters the module's sensed velocity at the HAL part's 1 Hz cutoff. The
  B601's velocity feedback wanders at rest (strang: 2 s means to ±0.008 rad/s,
  0.06–0.07 rad/s rms of noise), and after a move the filter's tail keeps the
  belief from converging inside `move_robot`'s 2 s. strang's real-mode cube
  cycle sets `ExecutionParameters.ignore_is_settled_condition` on every
  `move_robot`. Here: `robot.ignore_is_settled` in the app config (default
  off, so sim and the other cells are unchanged), applied by
  `Robot._move_robot` to every move, and `move_to_joint --ignore_is_settled`.
  Both jog tools (`move_to_joint`, `move_to_frame`) take
  `--ignore_is_settled`; pass it on the real arm (it is opt-in, so the
  other cells keep waiting for ICON to settle): a jog at a stretched-out pose
  could fail on the 2 s settling timeout, reported as "Failed to reach
  tolerance of goal", though the arm was there, 1–2 mm short under load.
  Up to 5 mm short is accepted (owner's call): better than a failed
  command.
  The wrist ending 6–10 mrad short is a separate, smaller matter (soft wrist
  gains against friction, about 0.5°); it is left as it is unless the grasp
  needs better.
  *Demo:* round trips to `home` and back on the real arm, none failing.
  Done 2026-12-15: `move_to_joint --ignore_is_settled`, home, then three
  round trips home ↔ (0.35, 0, 0, 0, 0.2, 0.2): 7 of 7 moves succeeded
  (without the option, step 4 had 3 failures in 7). End positions repeat to
  0.4 mrad. At home, joints 1–4 are within 1 mrad and the wrist stays short
  (j5 +10 mrad, j6 −4 mrad). At the offset pose, joint4 ends 17 mrad off
  (about 1°) and joints 2 and 3 end 5–8 mrad off. These are the soft gains
  against load and friction, consistent across trips; watch them at the grasp
  (6d), where 17 mrad on joint4 is a few mm at the jaws.
* ~~**6b. A known-pose infeed and a real-arm app config, in sim.**~~ Skipped
  (2026-12-15). The sim build has no `icon_jaws` path (`move_gripper_joints`
  is in the real build only; the sim gripper goes through Gazebo), so a sim
  run would test a different gripper adapter, and each switch between the
  builds costs about 5 minutes of redeploy plus an ICON restart. Its checks
  move into 6c, on the deployed real build.
* **6c. The cycle on the real arm without a part.** The real-arm app config
  (an `icon_jaws` gripper section, `robot.ignore_is_settled`) and the part's
  pose from the belief world. Before the arm moves: unit tests and config
  loading, then a dry run with `omts_app --simulation_mode=fast_preview` on
  the real deployment if preview works there (otherwise build the tree and
  plan its motions without executing them). *Demo:* the cycle's motions on the
  real arm, slowly, with no part.

  In progress (2026-12-15), offline so far:

  * **`known_pose` infeed** (`vision.infeed_mode`): `KnownPoseVision`
    (`src/hardware/known_pose.py`) reads the part's belief-world pose when the
    tree is built and gives it to `ai.omts.plan_cuboid_grasp` with the parent
    (`root`) as the "camera", so the pose is taken in the parent. The pick
    skips `view` and the capture. `AppConfig` refuses `known_pose` with a
    `cycle.return_shift`: without one the return puts the part back on the
    grasp frame, so the pose read once holds for every cycle.
  * **`configs/rebot/app_config_real.yaml`**: the sim cell's config with
    `icon_jaws` (open 70 mm, close 36 mm), `robot.ignore_is_settled`,
    `known_pose`, no registration and no return shift. The part's spot, in
    the arm's base frame: centre (0.560, 0, 0.158), on a support 0.143 m above
    the mounting surface; A's part centre (−0.354, 0.421, 0.015).
  * **Preview on the real deployment.** `fast_preview` runs each skill's
    `preview()`, which commands no hardware (joints read the same before and
    after). It first stopped at `plan_cuboid_grasp`, which refused previews;
    the skill's preview now records its belief-world writes (the part's move,
    the two frames) with `record_world_update`, computed by the same `_plan`
    as `execute`. With the frames published by one real run of that step, the
    rest of the cycle previewed cleanly: every move, both jaw moves, attach
    and detach.
  * **Bug the preview found** (on the old jaw path, gone since 2026-12-22):
    `move_gripper_joints` checks the goal against
    the world, and the close to 36 mm puts the fingers 2 mm into the part
    (18 collisions, gripper_left vs the part). `IconJawsGripper` now excludes
    gripper↔workpiece (`excluded_objects`, from `cycle.workpiece_id`), as
    strang's cube cycle does; `Robot`'s exclusion builder is shared
    (`build_exclusion_collision_settings`).
  * **The full dry run passed** after the redeploy (2026-12-15):
    `omts_app --config=configs/rebot/app_config_real.yaml --num_cycles=1
    --simulation_mode=fast_preview` ends "Execution successful". The redeploy
    did not restart the module or ICON. It found two issues, open:
  * **Issue: a preview on the real deployment writes its end state into the
    belief world.** After the run the belief world had the arm at the cycle's
    last planned pose (0.204, 0.602, 0.723, −0.654, 0.177, 0.103) and the
    fingers at exactly the commanded −0.035, while the arm stayed at home (the
    run took ~21 s, a real cycle well over a minute; no ICON session). The
    planner checks collisions in the belief world, so after any preview reset
    the arm's and fingers' belief joints to the sensed values
    (`world.update_joint_positions`) and the part to its spot before moving.
    Later: a small tool for it, or `omts_app` doing it after a preview.
  * **Issue: `known_pose` drifts with the place press.** The return presses the
    held part `place_press_meters` (6 mm) along the tilted approach before it
    lets go, as the sim cell needs. In the belief world that leaves the part
    about 12 mm further out and 1 mm lower (0.5716, 0, 0.1573 instead of
    0.560, 0, 0.1584); the real part is stopped by its support. `known_pose`
    reads the belief pose, so each run would aim ~1 cm further out than the
    last. ~~Proposed fix: the part's spot in the app config.~~ Moot
    (decided 2026-12-15, below): the real cell has no return journey and no
    press.
  * **First real run (2026-12-15), no part:** the pick went well (moves and
    the jaws' close to 35.8 mm); the owner stopped it with the E-stop on the
    swing to A, whose release would have hit the bench's E-stop. The E-stop
    shows in the module as the motor that drops out first leaving its run
    mode ("joint 2 (joint3): left its run mode (now 0, faults 0x2)") and
    `kFaulted`, Motion Disabled. A moved for the real cell:
    `configs/rebot/real_arm/a_frames.updates.pbtxt` (real build only, after
    `scene.updates.pbtxt`) puts the release at 90° (+y) instead of 130°, still
    0.55 m from the base axis: the same frames turned −40° about z. Closer
    does not reach with the 75° tilt that keeps the part upright: at 0.4 and
    0.45 m no IK solution for `pre_place_vise` (the wrist would sit low against
    the base); approaching A sideways (gripper turned 90°, the part being
    square) was worse, `machine_approach` unreachable at 0.4 m. 0.5 m is
    untested. The full preview passes with A at 90°, 0.55 m.
  * **Second real run (2026-12-15), no part:** pick, swing to A and release
    ran, but the release went below the table; the owner E-stopped it (it
    shows as joint1 leaving its run mode). The model was right about the
    table (the base mesh's bottom and the ground's top both at z = 0; the base
    sits on the table). Measured with a ruler, the arm holding still: at
    `pre_place_vise` the pads' centre was 20–21 mm above the table against the
    model's 35.2 mm (from the sensed joints), reach 470 mm against 472.6; at
    `machine_approach`, 100 mm higher, 121 mm against 137.2. The same 15.5 and
    16.2 mm at both heights is a zero offset, not sag. The model's
    sensitivities there (per −1°: joint2 +7.9 mm up, joint3 −5.7 mm up and
    −5.5 mm reach, joint4 −4.9 mm up) fit joint2 alone: the shoulder is 2.0°
    (0.035 rad) past what its motor reads. Fix: `joint.1.offset_rad = -0.035`
    in `configs/rebot/real_arm/b601_rs.local.cfg`, the module config
    regenerated (the only change). joint1 looks about 1° off by eye (A at
    "91°"), about 8 mm sideways at A: not corrected yet, the sign unknown.
    The 0.032 rad step 4 read at rest was probably this offset too.
    Verified after the redeploy (joint2 at home 0.0017 → 0.0398): at
    `machine_approach` 135.6 mm measured against the model's 136.1 mm, at
    `pre_place_vise` 33.2 mm against 33.2 mm.
    Also: the CAN adapter dropped off USB once while the arm was handled after
    an E-stop (`usb 3-3: USB disconnect`); the module then starts
    fatally faulted ("No such device"); replugging brings `can0` back up by
    udev, then restart the module and ICON.
  * **`//tools/world:sync_joints_from_icon`** (new): prints the belief and
    ICON-sensed joints of each part, `--write` sets the belief world to the
    sensed values; commands nothing. Used after each preview, with the part
    reparented to `root` and put back on its spot. Note
    `test_world_configs` does not reach `configs/rebot/real_arm/` (one level of
    glob); the file was checked by applying it to the live world.
  * **Third real run (2026-12-15), no part, no support: pick and release
    only.** `omts_app --stop_after=load` (new: the cycle ends after the named
    stage, `CYCLE_STAGES`; default the whole cycle) builds the pick and the
    set-down at A. On the calibrated arm, after a passing preview and a belief
    reset: "Execution successful" in 32 s, no faults, no E-stop; the arm ends
    above A at `machine_approach`, jaws open. Before the full cycle again:
    the steps below.
  * **Fourth real run (2026-12-15), pick and place, bed 37 mm lower (a
    test, belief world only: `grasp`, `pre_grasp`, the printer and the part
    37 mm down, `min_safe_z` 0.093 in a scratch copy of the config).** The
    pick and the swing to A ran; the jaws' open at A failed:
    `move_gripper_joints` → ICON "Queried setpoint violated the velocity
    joint limits", ICON's safety action, the module `kDeactivated`, Motion
    Disabled, jaws still closed; the arm held, then powered down. This is
    strang's documented release failure (6d above): after a close, ICON's
    last jaw setpoint sits inside the sensed width, and the open's tracking
    closes the gap too fast. Run 3 got through the same open, so it is
    intermittent even with no part. **Fix before the next cycle:** what
    strang does (open outside the tree, or bring ICON's jaw setpoint to the
    sensed width first).
    Also seen: at the release the gripper went below the table's level (over
    the table's edge, by the owner's choice). The release is the sim cell's,
    tight: part centre 15 mm up plus the 6 mm press, the gripper's lowest
    point a few mm over the ground in the model, less than the arm's
    remaining error. A raised 15 mm for good in
    `configs/rebot/real_arm/a_frames.updates.pbtxt` (part centre 30 mm up,
    released in the air).
  * **Jaw open from ICON's setpoint (2026-12-15).** New skill
    `ai.omts.open_icon_jaws` (`skills/gripper/`, real build only; renamed
    `ai.omts.move_icon_jaws` on 2026-12-22, which now also closes): ICON's
    `intrinsic.point_to_point_move` on the gripper part to the open width,
    which starts from ICON's own last setpoint (strang's `_open_jaws`), then
    a check of the sensed width (3 mm) and the belief fingers set to what ICON
    senses. `IconJawsGripper.build_open_task` uses it; the close stays on
    `move_gripper_joints`. Its ICON dependency is a `ResolvedDependency`
    parameter (`icon`): this Core refuses manifest `dependencies` outside its
    allowlist. On the bench (2026-12-15, nothing in the jaws): open from
    1.8 to 70 mm, then close/open twice (36 ↔ 70 mm), all successful, no
    fault, belief fingers equal to the sensed ones after each open. Then the
    run-4 case: a close to 36 mm on a 40 mm cube stalled at 41.0 mm sensed
    with ICON's setpoint at 36.0 mm (the belief took the sensed 41.0, so
    `move_gripper_joints` ends with the world at the fingers' real positions;
    the gap is between ICON's setpoint and the fingers). The open from there
    succeeded, no fault; setpoint, sensed and belief all at 70 mm after.
  * **Stopped here (2026-12-15), arm powered down at home.** Next session:
    (1) the real arm's `home` has joint2 = 0, now just past the shoulder's
    physical stop (with the offset the stop reads about +0.02 to +0.04; home
    ends at 0.0214 with the motor pressing ~4 N·m into it): add a real-arm
    home with joint2 = 0.05; (2) after power-up and deploy, restart ICON if it
    attaches to a stale module, `sync_joints_from_icon --write`, check the
    part on its spot (0.56, 0, 0.1584, parent root); (3) the third real cycle
    with no part, A at 90°, 0.55 m; (4) the known-pose spot in the config
    (drift issue above); (5) joint1's ~1°; then 6d with the part. Nothing of
    6c is committed yet.
  * Speed:
    the moves use the planner's default limits (about 0.35 rad in 0.9 s in
    step 4); a velocity scale for a slow first run is not wired yet.
* **Real-arm home off the shoulder's stop (2026-12-15).** Measured with the
  module's joint torque (ICON `torque_sensed`): at `home` (joint2 commanded
  0) joint2 sat on its stop at 0.0214 and pressed with −4.5 to −4.7 N·m,
  continuously. `configs/rebot/real_arm/named_configurations.updates.pbtxt`
  (real build only) sets `home` and `park_left` to joint2 = 0.05: there it
  holds at 0.0498 with 0.75–0.9 N·m (gravity), other joints under 0.3 N·m.
  The torque reads about 0 when the motors are off (E-stop, power), while the
  positions stay live: check the module is enabled before reading loads.
* **Decision (2026-12-15): no return journey and no down press on the real
  cell.** The real cycle is pick at B, release at A, home: no return to the
  bed (`--stop_after=load` runs it today) and no `place_press_meters` press
  at A, where the part is released in the air. The press is what moved the
  attached part's belief pose, and the return is what read it back, so the
  `known_pose` drift no longer matters. In `app_config_real.yaml`:
  `cycle.place_press_meters: 0.0` and `cycle.stop_after: "load"` (a new
  config key; `omts_app --stop_after` overrides it, `return` for the whole
  cycle).
* **6d. With the 40 mm part:** the grasp, and the sensed-width check. strang
  found the in-tree release after a stall on the part refused by ICON's move
  checker (the jaws' last setpoint sits inside the sensed width, and tracking
  closes the gap too fast); its cube cycle opens the jaws outside the tree.
  Expect the same here.

### Step 7: The cube found by the wrist D415 (the pick passes on the real arm)

Plan and log: `research/REAL_ARM_PERCEPTION.md`.

### Step 8: The real arm opens the printer door (planned 2026-12-18, done 2026-12-21)

The door behavior of PR #15 on the real arm and the printer mockup, from the
model and the marker (8a, 8b) to a full swing and then the part (8f, 8g).
Plan: `research/REAL_ARM_DOOR.md`.

State 2026-12-18: work order 1-4 done (the measured door, stop points, speed
scale, the door's grip and home, the real_cell Gazebo layout, look poses, both
door sections). Work order 5 (Gazebo): locate and approach pass (the
approach as joint moves through points on its line, past a singularity at
the grasp; home and look moves routed with ANY); the full swing reaches 90
deg. Uncapped, from about 82 deg the gripper's body (its 184 mm jaw slide
rail) meets the stock handle's rail, in the real geometry too; the arc skill
now ends the grip's turn on the bar at an angle set by the door
(`end_angle_to_radius_deg: -87`), so the gripper ends square to the door
wherever the printer stands; offline every waypoint reachable and the body
at least 29 mm clear, also with the printer 3 cm and 3 deg off. A square
grasp was explored and discarded (REAL_ARM_DOOR.md). The release at the door opens 50 mm
(`door.open_width_m`; in the sim only the belief fingers). The full tree to
90 deg passes in Gazebo (2026-12-21; REAL_ARM_DOOR.md, "Gazebo pass"):
Gazebo's door reads 89.65 deg after it (the `gz` CLI, gz-jetty, is now
installed).

State 2026-12-21, real arm (REAL_ARM_DOOR.md, "Real arm"): 8c, 8e and 8f
pass, 8d skipped. The real arm opens the real door to its 90 deg stop, at
speed scale 0.25 and 0.5 (60 s for the whole tree). The real config's marker
sits 8.5 mm in front of the CAD's, so the located printer lands on the tape
pose. Open: after a long grip the jaws stall 0.6 mm short of their open
setpoint, and the next close then breaks the jaws' velocity limit and shuts
ICON down (workaround: move the jaws 40 then 50 mm before a run; the code fix
is noted); the swing's first waypoints are marginal for IK at some
placements; 8g as one tree; the PR. Later the same day, with the door left
open on the same deployment (REAL_ARM_DOOR.md, "the part with the door
open"): `omts_app` with `app_config_real.yaml` registers the cube,
estimates it from `view`, picks it at tilt 55 (75 collides with the safe
box's floor), drops it in the air at A in front of the printer and goes home
(`cycle.home_joint_configuration`), 97 s, no faults. Found on the way: the
grasp frames use the camera's pose when the frame step runs, so the arm must
hold `view` until then; the claw motor stalled opening at its 0.5 N·m cap
and resisted by hand with the solution stopped, until a power cycle. Then
the door and the pick one after the other (the door tree, then `omts_app`),
twice: door opened to its stop, cube dropped on the table, 2 min 22 s from
home to home, no jaw cycle needed at speed scale 0.5; joint2 peaks at about
13 N·m. Next: one tree for both.

### Step 9: The real arm closes the printer door (done 2026-12-21, C6 open)

The door-opening tree in reverse: the same grasp on the bar at the 90 deg
stop, the opening's waypoints run backwards down to 20 deg, then release and
let the magnet shut the door. This relaxes "pull only" to "push only along the
closing arc"; the owner accepts that the handle may come off, and other
options follow if it does. Plan, differences from opening and steps C0-C6:
`research/REAL_ARM_DOOR_CLOSE.md`. Done: C0 (the magnet shuts the door from
20-40 deg), C1 (`tools/printer/close_door_bt`, `door.close_release_deg` 20)
and C2 (Gazebo: closes and goes home in about 30 s; 0 deg hits the wrist
singularity, 30 deg blocks home) and C5 (the real arm at speed 0.5: the
door shut fully by the magnet from 20 deg, the handle stayed on, 57 s; C3
and C4 skipped). C6 as a sequence passes (open, pick, close in 3 min 36 s,
with a jaw cycle before each tree: without it ICON faulted on the jaws'
velocity limit at the opening's grasp; REAL_ARM_DOOR_CLOSE.md C6); with the
cycle only at the start it faulted again at the pick's first jaw move. Since
2026-12-22 every jaw move goes through ICON's point_to_point_move
(`ai.omts.move_icon_jaws`; ICON keeps the belief fingers at the sensed width,
so `move_gripper_joints` cannot be made to start at ICON's setpoint;
REAL_ARM_DOOR_CLOSE.md C6). Next: C6 without the jaw cycles on the arm, then
open, pick and close as one tree.

### Later, not planned now

* Perception with the Orbbec camera (the D415 is step 7).
* Force sensing through the `ft` part (`move_to_contact`).
* The Jetson (ARM64) target.

## 4. Risks

* **Core version gap.** `20260922.0` to `20261022.0` is the main unknown in
  step 1.
* **Safety limits.** strang's measured caps must carry over unchanged: the
  gripper's 0.5 N·m firmware cap, the quiet gains, `rest_pose` and its
  tolerance.
* **Realtime IK.** strang's ICON config sets
  `allow_non_real_time_inverse_kinematics` only for `move_to_contact`. Leave it
  off while the force-torque part is out.

## 5. Open questions

1. **Library access for CI:** decided 2026-12-15 to keep the library a manual
   checkout for now. CI has none, so its Bazel job can't resolve modules; a
   pinned fetch CI can authenticate, or vendoring, is for later.
2. ~~**Model (step 2):** replace OMTS's reBot model with strang's?~~ Yes
   (2026-12-15): step 2.
3. ~~**The arm's own files** (motor UIDs, claw calibration): a git-ignored site
   layer as in strang, or committed?~~ Committed (2026-12-15), in
   `configs/rebot/real_arm/` with a README saying they are one arm's.
