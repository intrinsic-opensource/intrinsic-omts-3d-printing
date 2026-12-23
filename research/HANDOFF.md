# Handoff: 3D Printer Tending

Current state and plan for the printer-tending project, so work can continue on
any machine. The printer-side design is [`PRINTER_UNLOADING.md`](PRINTER_UNLOADING.md).
This file records what has been decided and what to do next.

---

## 1. Where Things Are

| Item | Location |
| --- | --- |
| Repo | `https://github.com/intrinsic-opensource/intrinsic-omts-3d-printing`, branch `added-rebot-solution` |
| Research commit | `87a4fb8` "Printer unloading viability research", on top of upstream `main` at `48be90d` (#151). Upstream has since been merged in through #156. |
| Cluster-native plan | `research/CLUSTER_NATIVE_HANDOFF.md`: where the cell deviates from Intrinsic Core's services-and-skills design, and the steps to close it. C1 (the cell registers its own pose estimator with a skill) is done. |
| Real arm | [`research/REAL_ARM.md`](REAL_ARM.md): the real reBot B601-RS through the actuator_chain ICON hardware module (`--//:rebot_hardware=real`): status, deploy and run, calibration, the wrist D415 and the real pick, opening and closing the printer door, the pick and the door cycle as stored processes on the cluster ([`REAL_ARM_CLUSTER_PICK.md`](REAL_ARM_CLUSTER_PICK.md), [`CLUSTER_DOOR_CYCLE.md`](CLUSTER_DOOR_CYCLE.md)), faults, decisions and a run log (section 5g points there) |
| Printer design notes | `research/PRINTER_UNLOADING.md` (trimmed 2026-10-22; the full feasibility study, including the SO-101 evaluation, is at commit `d2501bb`) |
| Arm comparison (decided) | Summarized in section 6.3; the full comparison (`ARM_SELECTION_REQUEST.md`) is in git history at `6f15cc8` |
| SO-101 URDF | `research/so101_new_calib.urdf`, from the earlier SO-101 evaluation; superseded by the reBot decision |
| reBot URDFs | Base for the sim model: [Seeed-Projects/reBot-Isaacsim](https://github.com/Seeed-Projects/reBot-Isaacsim) `urdf/00-arm-rs_asm-v3/urdf/00-arm-rs_asm-v3.urdf` (MIT), which fixes the gripper limits (section 6.2). Originals: [Seeed-Projects/reBot-DevArm](https://github.com/Seeed-Projects/reBot-DevArm) `Rebot_Arm_description/` (Apache-2.0 / CERN-OHL-W-2.0). |
| Reference source | `intrinsic-core` checked out at the commit OMTS pins: `INTRINSIC_CORE_COMMIT` in `MODULE.bazel`: `50927e35`, the `20261022.0` release, since #169 (#161 had pinned the untagged commit `c40e02aa`). Check behavior against the pinned commit when it matters. |

Steps 1a–1d are done in simulation (section 5), which completes milestone 1:
the reBot picks a printed part with its gripper, carries it in Gazebo, and
places it, with RViz (the belief world) matching. Steps 3a–3c-2 are done
too, which completes milestone 2 (section 5b; step 3d is optional): OMTS's own
app runs the cell from the wrist camera, finding the part on a Prusa Core One's
bed, taking it to a drop-off and back. To deploy and run it, see
[`REBOT_OMTS_APP.md`](REBOT_OMTS_APP.md). The milestone 1 demo
(`//:rebot_demo`, `REBOT_DEMO.md`) was removed on 2026-10-30, once `omts_app`
did the same round trip with perception; it is in git history (`fd96df6`).

---

## 2. Setting Up the New Machine

```bash
# Upstream OMTS as origin (meshes are plain files; no Git LFS since #173)
git clone https://github.com/intrinsic-ai/intrinsic-omts.git
cd intrinsic-omts

# The 3D-printing fork, which holds the reBot cell
git remote add opensource https://github.com/intrinsic-opensource/intrinsic-omts-3d-printing.git
git fetch opensource && git switch -c added-rebot-solution --track opensource/added-rebot-solution

# intrinsic-core next to it, for reading drivers, skills and tutorials, at the
# commit OMTS pins (INTRINSIC_CORE_COMMIT in MODULE.bazel)
cd .. && git clone https://github.com/intrinsic-ai/intrinsic-core.git
cd intrinsic-core && git checkout --detach \
  "$(sed -n 's/^INTRINSIC_CORE_COMMIT = "\(.*\)"/\1/p' ../intrinsic-omts/MODULE.bazel)"
```

A clone made the way Intrinsic's getting-started guide does it
(`gh repo clone ... -- --revision=...`) has no fetch refspec, so `git fetch`
only gets `HEAD` and `main` tracks nothing. Fix it with
`git config remote.origin.fetch '+refs/heads/*:refs/remotes/origin/*'`,
`git fetch origin` and `git branch --set-upstream-to=origin/main main`.

`origin` is upstream (`intrinsic-ai/intrinsic-omts`) and `opensource` is
`intrinsic-opensource/intrinsic-omts-3d-printing`, where this work is pushed.

Perception (milestone 2, step 3b) also needs the NVIDIA pose estimator's
model assets, including the gated SAM 3 weights, exported once per machine;
see [`REBOT_OMTS_APP.md`](REBOT_OMTS_APP.md), quick start step 2.

The offline reach and clearance checks run through Bazel, which provides
numpy and scipy (`research/tools/README.md`). For other quick scripts (URDF
kinematics, 3MF parsing), install `numpy`. The original machine had no system
pip; it was installed per-user with `get-pip.py --user`, then
`python3 -m pip install --user numpy`.

---

## 3. Decisions Taken

### 3.1 Project decisions

| Decision | Consequence |
| --- | --- |
| **Arm: Seeed reBot Arm** | Replaces the SO-101 plan (study section 7, at commit `d2501bb`). The B601-RS is the working assumption until the variant is confirmed. |
| ~~**ICON support for the reBot is expected from Intrinsic Core**~~ Superseded 2026-12-15 | Was: hardware only, likely for the B601-RS; this project would not write or validate a driver. Neither the pinned Core nor Core's `main` has one (2026-12-14). Now: the real arm runs on `strang_prototype_icon`'s actuator_chain ICON hardware module (`hardware_modules/actuator_chain`, built in OMTS since step 1 of [`REAL_ARM.md`](REAL_ARM.md#1-status)), behind a build flag. The simulation model stays ours, and is to be corrected to the real arm's conventions (section 5g). |
| **Target compute: NVIDIA Jetson (Orin or Thor)** | ARM64 support is expected. Seeed sells reBot kits bundled with Jetson Orin or Thor. |
| ~~**Simulation first**~~ Superseded 2026-12-15 | Was: hardware waits for ICON support for the arm. Milestone 1 ran in Gazebo (`--operation_mode=sim`); the real arm now runs through the actuator_chain module ([`research/REAL_ARM.md`](REAL_ARM.md)), and new behavior is still rehearsed in simulation first. |
| **No target printer yet** | The target printer stays undecided; the project is currently tested with the Prusa Core One+ (Gen 2). Milestone 1 started in an empty cell; a stand-in printer joined in step 2a, and a Prusa Core One model replaced it in step 3c-2 as the cell's printer for now. |
| **Spiral workflow** | Start simple and add complexity in small steps, with something to demo at every step (section 5, and `CLAUDE.md`). |

### 3.2 From the study

Each is recorded in the study with its reasoning.

| Decision | Why | Study section |
| --- | --- | --- |
| Localize parts from the slicer's 3MF plate layout, not vision | The app starts each print and already has the 3MF; avoids per-job pose-estimator training | 4 |
| Plain RGB camera for presence checks (A, B, C), not depth | The project must be open source and accessible; the printer's own camera may cost $0 | 5 |
| **No force sensing** | Lets low-cost position-controlled arms qualify; accepts that short or collapsed prints go undetected | 4.3, 5.5 |
| Host-side loop, one behavior tree built per print job | The layout is only known per job; also the simplest "print done" detection (polling the printer API) | 1, 6.1 |
| Grasp planning through OMTS's `GraspPlannerInterface`, with a new plate-footprint backend as the default | Fits the localization/grasp split added upstream in #144/#150; MoveIt stays optional because it needs ROS 2 | 4.4 |
| Footprint grasp math in `src/core/footprint_grasp.py`, with a thin `PlateGraspPlanner` in `src/hardware/` | Pre-print layout validation must run without a solution connection, and `core/` cannot import `intrinsic.*` | 4.4, 6 |

### 3.3 Perception from the wrist camera (2026-10-26)

| Decision | Consequence |
| --- | --- |
| **Locate the print with an Orbbec camera on the wrist, as OMTS does** | Overrides two study decisions in 3.2: vision replaces the 3MF plate layout as the localization source, and a wrist depth camera replaces the fixed RGB camera. The plate layout stays as a later confidence check. |
| **Reuse OMTS and Intrinsic Core first; minimize custom code** | Part of the goal is to measure how easy the integration is. Every change to OMTS or a deviation from its design is flagged in the step that needs it. |
| **Run the reBot cell through `omts_app`** | The pick-and-place `rebot_demo` was custom; the perception milestone moves the cell onto OMTS's own app and tree, with `machine: None` like `lab_bb_01`. The demo was removed after step 3c (2026-10-30). |
| **No force sensing still holds** | OMTS's compliant touchdowns (`move_to_contact`) must become optional (milestone 2, step 3c). |

---

## 4. Open Questions

### 4.1 For Intrinsic Core

1. **Scope of the reBot ICON support:** expected to cover the hardware only,
   with no simulation model and no gripper. For simulation we use Intrinsic's
   generic Gazebo stand-in with a model built from the URDF (step 1b).
2. **Variant:** to be decided; the B601-RS is most likely.
4. **New (2026-10-20): expose `gazebo_hwm_stub_image` outside intrinsic-core.**
   A simulation-only hardware device for a new arm needs it, and OMTS patches
   the visibility for now (step 1b).
5. **New (2026-10-20): how will the reBot's gripper be exposed?** It is a
   motor on the arm's CAN bus. Step 1d simulates it as a pinch gripper
   commanded by `control_pinch_gripper` over GPIO signals (route a). If the
   real gripper is exposed differently, only the gripper device and
   `PinchGripper` adapter should need to change.
6. **New (2026-10-22): feature requests for faster iteration**, drafted in
   [`feature_requests/`](feature_requests/): keep RViz in sync without
   restarting `flowstate_ros_bridge`, and keep the Gazebo viewer valid across
   simulation resets.

7. **New (2026-10-26): does the NVIDIA pose estimator run on a Jetson, and
   which one?** `nvidia_pose_estimator_service` (FoundationPose with SAM 3)
   runs on the desktop GPU in sim, peaking at 15.3 GB with only the batch
   setting lowered (step 3b). A 16 GB Orin NX, whose memory is shared with
   the CPU, would not fit it as built; an Orin AGX (32/64 GB) or Thor would.
   Ask whether the service will expose FoundationPose's hypothesis count and
   FP16 precision, which the library already supports.
8. **New (2026-10-30): carry mimic joints into simulation**, drafted in
   [`feature_requests/mimic_joints.md`](feature_requests/mimic_joints.md).
   The reBot's fingers share one actuator, but Intrinsic's scene object
   conversion drops `<mimic>` (Gazebo itself supports it), and the gripper
   plugin drives each finger separately. In sim the fingers then come apart
   under contact: they drift while a grasp rests on the bed, and at release
   one finger can stay on the part or drag it. The cell presses the part
   onto its support before opening as a workaround.
9. **New (2026-11-04): keep only the top N SAM 3 proposals, by score**,
   drafted in
   [`feature_requests/sam3_top_n_proposals.md`](feature_requests/sam3_top_n_proposals.md).
   The pose estimator runs a pose search on every proposal above an
   absolute threshold, unsorted and uncapped, and a generic prompt's scores
   depend on the part's shape (step 4c-2). A top-N cut would bound the cost
   in any scene and make the threshold part-independent.

### 4.2 Open project questions

1. **Target printer and firmware.** Deferred: decides the status API, camera
   source and 3MF variant. The cell uses a Prusa Core One model for its
   geometry (step 3c-2); the project is currently tested with the Prusa Core
   One+ (Gen 2), but whether the Prusa is the target is undecided. Needed
   before the printer adapter and per-job cycle (after milestone 2).
2. **Sheet swap or direct part grasping.** The study assumes direct grasping
   as the harder case.
3. **Is the uncovered "collapsed or short print" case acceptable?**
4. **MoveIt backend:** worth its ROS 2 setup for printed parts, or is the
   footprint planner enough?

---

## 5. Milestone 1: The reBot Replaces the UR in Simulation

Goal: OMTS runs a pick-and-place cycle in simulation with the reBot instead of
the UR5e, in an empty cell. Each step below ends in a demo.

### Step 1a: The reBot is in the world

**Status: done (2026-10-20).** Deployed to the local cluster in sim.

* New solution target `//:rebot_solution` (root `BUILD`), deployed in sim by
  default, with only the Gazebo simulator and the reBot. It is a separate
  target rather than a `//:setup` value: `tests/unit/test_behaviors.py` parses
  `omts_solution`'s text and requires its current shape, and a separate target
  leaves `omts` and `lab_bb_01` untouched.
* New model `models/rebot_b601_rs/`, generated from the reBot-Isaacsim RS URDF
  (section 6.2) by the new `//tools/models:urdf_to_sdf` (numpy only, unit
  tested in `tests/unit/test_urdf_to_sdf.py`). It writes one simplified,
  colored visual GLB and one coarse collision GLB per link (about 7 MB in all).
  The model is static for now; its README lists the step 1b and 1c follow-ups.
* Verified: `gz sdf -k` passes, `sdf_scene_object` converts the model, an
  offline render shows the arm assembled correctly at two poses,
  `bazel build --nobuild //...` passes, and all 22 unit tests pass.
* **Demo:**

  ```bash
  bazel run -c opt //:rebot_solution -- --address=localhost:17080
  ```

  The reBot stands alone in the world and in Gazebo.

* Result: the belief world holds `rebot` and `root` only. Gazebo
  (`rs-gazebo-simulator-0`) spawned the model with all eight joints and
  attached a `JointPositionController` to each
  (`/model/rebot/joint/<joint>/0/cmd_pos`).
* Learned for step 1b: Gazebo logs "The resource config proto for 'rebot' is
  not a HardwareModuleConfig, will not add a HardwareModuleLauncher system to
  it". ICON control in sim is attached through a hardware module config on the
  resource, which is what the step 1b hardware device provides.

### Step 1b: The reBot moves

**Status: done (2026-10-20).** Deployed to the local cluster in sim.

What was built:

* **Arm and gripper split into two objects.** Gazebo's simulated hardware
  module infers one joint group from all of a model's joints, which would have
  made the fingers part of an 8-DoF "arm". The converter gained
  `--root_link`/`--exclude_links`. `models/rebot_b601_rs` is now the 6-joint
  arm, and `models/rebot_b601_rs_gripper` is the gripper, mounted on the
  flange like the UR cell's Robotiq.
* **Simulation-only ICON hardware device** `ai.intrinsic.rebot_b601_rs`: the
  arm scene object (with `intrinsic:ik_solver` `kinematic_chain`, a `flange`
  frame, joint limits and the `home`/`ready` named configurations) plus a
  service shipping Intrinsic's Gazebo stub image.
* **Cell config** `configs/rebot/`: an ICON config with one `HalArmPart` on
  module `rebot`, the gripper attachment with `tool_frame` at the fingertips,
  and two top-down demo frames, `demo_a` and `demo_b`.
* **`//:rebot_solution`** now also installs ICON, the motion planner and the
  `move_robot`/`move_to_contact` skills (`Robot` looks up both when it is
  built). Instance names follow the OMTS defaults (`gripper`, `tool_frame`,
  `icon`), so the existing jogging tools work with `--arm_part_name=rebot`.

**Demo** (all 10 moves of two loops succeeded; the tool reaches the demo frames
within micrometres):

```bash
bazel run -c opt //:rebot_solution -- --address=localhost:17080
for i in 1 2 3; do
  bazel run //tools/jogging:move_to_joint -- home --arm_part_name=rebot
  bazel run //tools/jogging:move_to_joint -- ready --arm_part_name=rebot
  bazel run //tools/jogging:move_to_frame -- --frame=demo_a --arm_part_name=rebot
  bazel run //tools/jogging:move_to_frame -- --frame=demo_b \
    --motion_type=LINEAR --arm_part_name=rebot
done
```

Learned (friction worth knowing):

* **Intrinsic's stub image is not visible outside intrinsic-core**, and neither
  is the base image needed to build our own. OMTS patches the visibility
  (`bazel/patches/gazebo_hwm_stub_visibility.patch`), next to the existing
  Robotiq patch. Question 4.1.4 asks Intrinsic to expose it.
* **`hardware_module_manifest` requires a real-mode `image`**, despite the
  attribute being optional. The device passes the stub for both modes.
* **A service's `default_config` must be a `google.protobuf.Any` textproto.**
* **Right after a deploy, the first move fails** with `move_robot` "connection
  refused" until Gazebo has started the hardware module and ICON has enabled
  motion (a few seconds). Wait for "[rebot] Now enabled" in the
  `rs-gazebo-simulator-0` logs.
* **RViz works through `flowstate_ros_bridge`**, which `//:rebot_solution`
  deploys. It runs in sim even though its manifest has no `sim_spec`. Over
  Zenoh it publishes `/tf` (the whole belief world, frames like `rebot/link1`,
  `gripper/tool_frame`, `root/demo_a`, fixed frame `root`) and
  `/workcell_markers` (one mesh marker per link, fetched from the bridge's
  `/flowstate_get_resource` service). No URDF is needed. Open it as a Zenoh
  client of the local cluster with the cell's config:

  ```bash
  export RMW_IMPLEMENTATION=rmw_zenoh_cpp
  export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/127.0.0.1:7447"]'
  ros2 run rviz2 rviz2 -d configs/rebot/rebot.rviz
  ```

  One launch showed TF but no meshes; relaunching RViz fixed it.
* **The bridge gives up if the executive is not up when it starts**, and then
  never publishes. After a deploy, restart it if `/tf` stays empty:
  `kubectl -n app-resources delete pod rs-flowstate-ros-bridge-0`.
* **`/joint_states` uses UR joint names.** The bridge's default config
  hard-codes `override_joint_names` (`shoulder_pan_joint`, …) and
  `robot_base_frame_id: robot/robot/base_link`. The values are the reBot's,
  only the names are wrong. RViz doesn't care, but MoveIt or anything matching
  joints by name would: give the cell its own bridge config with `joint1`…
  `joint6` and `rebot/base_link` when that is needed.
* **Reload the Gazebo viewer after a redeploy or `--reset_sim`.** Each one
  rebuilds Gazebo's world, and a viewer that stays connected can keep stale
  entities. Symptoms seen here: arm links drawn scattered, and the nested
  gripper drawn at the origin while Gazebo had it mounted and moving.
* **Inspecting Gazebo directly:** the simulator container has no shell, but
  its gz-transport is reachable from the host with the local `gz` tools:

  ```bash
  export GZ_PARTITION=intrinsic_sim GZ_IP=10.42.0.1 \
    GZ_RELAY=$(kubectl get pod -n app-resources rs-gazebo-simulator-0 \
      -o jsonpath='{.status.podIP}')
  gz topic -e -t /world/default/pose/info -n 1   # live model/link poses
  gz service -s /world/default/generate_world_sdf \
    --reqtype gz.msgs.SdfGeneratorConfig --reptype gz.msgs.StringMsg \
    --timeout 20000 --req ''                     # the SDF Gazebo is running
  ```

  `GZ_IP` is the host's `cni0` address. In that SDF the gripper is nested in
  the `rebot` model with a fixed joint from `link6`, as intended.
* **Top-down is exact only in part of the workspace.** `joint4`'s upper limit
  (1.69 rad) stops the tool pointing straight down at some points, for example
  0.30 m out and 0.20 m up. Straight down works from about 0.25 to 0.40 m out
  and 0 to 0.15 m up (offline IK, checked live at the demo frames).

### Step 1c: The reBot picks and places a printed part

**Status: done in the belief world (2026-10-20); Gazebo does not carry the
part.** Superseded by step 1d, where the gripper carries it in Gazebo.
Deployed and verified in local simulation. Watch the demo in RViz. Decided
2026-10-20: keep this stand-in for now; step 1d makes Gazebo carry the part.

* Added `models/rebot_printed_part/`, a 40 × 40 × 30 mm, 20 g model with a box
  collision and a GLB visual, and fixed source A / destination B frames in
  `configs/rebot/rebot_pick_place.updates.pbtxt`.
* Added `models/rebot_ground/`, a static 2 × 2 m slab (box collision, GLB
  visual) with its top surface at `z=0`, so the printed part starts on solid
  ground instead of falling through empty space.
* Ground-to-part collision is excluded only on the position-only contact and
  immediate retract segments; transit keeps ground collision checking enabled.
* Added `//src:rebot_demo` / `//:rebot_demo` and a reBot-specific behavior tree.
  It uses `GridInfeedStrategy`, position-only linear approaches, and
  `attach_object_to_robot` / `detach_object` as the temporary sim-only grasp
  stand-in. The same part transfers A→B→A each cycle, so it can repeat without
  finger actuation or resetting the world.
* No gripper-finger actuation or `GripperInterface` implementation is included
  in this step. Defer it until Intrinsic confirms how the real reBot gripper
  will be exposed.
* **Demo:** `bazel run -c opt //:rebot_solution -- --address=localhost:17080`,
  then `bazel run //:rebot_demo -- --address=localhost:17080`. The tree performs
  A→B→A transfers; use `--num_cycles=N` to repeat the round trip.
* Verified: scene-object builds, `bazel build --nobuild //...`, focused
  behavior and config-schema tests, and two simulated A→B→A cycles via
  `bazel run //:rebot_demo -- --address=localhost:17080 --num_cycles=2`.
  Sampling the belief world during a cycle showed the part reparented to
  `rebot`, following the tool A→B→A, and returned to `root` on detach.

Learned:

* **`attach_object_to_robot` changes only the belief world; Gazebo's part
  stays put.** Simulation syncs Gazebo → world service (`sim_world`), never
  belief → Gazebo, so reparenting has no physical effect. Sampled
  `/world/default/pose/info` during a cycle: the part stayed at A throughout.
  Gazebo welds a part to the tool only through a gripper plugin. The weld-only
  option is `FixedJointGripper`, which Intrinsic enables for an EOAT
  `SuctionGripperConfig` and commands through ICON digital I/O. It needs the
  same simulated-DIO setup as route 2 below. Gazebo's stock `DetachableJoint`
  plugin survives SDF conversion but is triggered by gz-transport topics,
  which a behavior tree cannot publish.
* **RViz skips SDF primitive visuals.** `flowstate_ros_bridge` draws only
  visuals with a mesh `geo_ref`; `<box>` visuals are stored inline and
  silently dropped. Both new models therefore use GLB visuals (boxes written
  with `tools/models/urdf_to_sdf.write_glb`) and keep box collisions.
* **The bridge fetches meshes once, at pod start,** and a redeploy does not
  restart it. It does notice objects added later, but publishes a marker
  message for only those, and `/workcell_markers` keeps just the last message
  (`KeepLast(1)`, transient local). An RViz opened afterwards then shows only
  the new objects: after adding the wall, RViz showed the wall but not the
  robot. After adding objects, restart it:
  `kubectl -n app-resources delete pod rs-flowstate-ros-bridge-0`.
* **The part creeps up about 1 mm per transfer** in the belief world (z 0.017
  → 0.018 → 0.019 over one round trip): the attach captures the tool's actual
  pose, which settles slightly differently at grasp and place. Harmless for a
  few cycles; snap the part to its nominal pose after detach if long runs
  need it.

Gripper actuation in sim, investigated 2026-10-20 and deferred:

* **World updates don't move the fingers in Gazebo.** Setting the gripper's
  joints in the belief world (`update_object_joints`) changes nothing in the
  simulation.
* **Gazebo actuates an object as a gripper only when its instance has a gripper
  service config** (`WorldObjectPlugin` in intrinsic-core's
  `intrinsic/simulation/world/world_object_plugin.cc`). It then replaces the
  per-joint controllers with an actuated-gripper plugin that finds the
  prismatic joints itself. Two of Intrinsic's routes fit:
  1. **`PinchGripperPart`**, the Robotiq resource-type style: the gripper scene
     object plus Intrinsic's pinch-gripper server service. In sim, Gazebo serves
     the `GenericGripper`/`PinchGripperServer` API. No Intrinsic skill commands
     that API, so it would need a host-side call or a small custom skill.
  2. **`PinchGripperRealtimeControlServiceConfig`** with Intrinsic's
     `control_pinch_gripper` skill (grasp/release, usable as a `bt.Task`). The
     service signals the gripper through ICON digital I/O, so it also needs
     simulated DIO on the arm's module (a `DigitalInputOutput` plugin in the
     SDF, as the UR models have), a `HalADIOPart` in ICON and the signal
     mapping.
* Step 1c uses **no actuation**: it attaches the part to the robot with
  `attach_object_to_robot` as a sim-only stand-in. Real finger motion is later
  work.
* How Intrinsic's hardware support will expose the real gripper (a motor on
  the arm's CAN bus) is unknown; ask before investing in either route.

### Step 1d: The gripper moves and attachment works in simulation

**Status: done (2026-10-20).** Deployed and verified in local simulation with
command path a (`PinchGripperRealtimeControlServiceConfig` with
`control_pinch_gripper`). The part now moves in Gazebo, not only in RViz.

What intrinsic-core does, checked 2026-10-20 (`intrinsic/simulation/`):

* **Gazebo creates a sim gripper only for hardware-device instances.** At
  startup it lists hardware devices (`ListHardwareDevices` in
  `gazebo/server_main_impl.cc`) and configures a gripper plugin when the
  device's service config is one of: `PinchGripperPart`,
  `PinchGripperRealtimeControlServiceConfig`, `PinchGripperOpcuaServiceConfig`,
  an EOAT `GripperConfig`, or the suction equivalents. A plain scene object
  gets only per-joint controllers no skill can command.
* **The pinch-gripper plugin both moves the fingers and holds the part.**
  `ActuatedGripperPlugin` drives every prismatic or revolute joint with finite
  limits (both reBot fingers qualify). When a grasp stops at an object (and the
  commanded opening is under 2 cm), it welds the object touching a "sticky"
  finger link with a `FixedJointGripper` fixed joint. So one route gives both
  finger motion and a reliable carry, with no friction tuning.
* **In sim, route a needs no ICON digital I/O.** The gripper service
  (`gripper_services.cc`) skips the configured ICON endpoint in sim and talks
  to Gazebo's simulated GPIO service (`<simulation server>:12394`), where the
  gripper plugin registers the configured signals. The planned `DigitalInputOutput`
  SDF plugin and `HalADIOPart` were not needed; they matter only for real
  hardware.

What was built, one demo per sub-step:

1. **1d-i: the fingers move on command.** `models/rebot_b601_rs_gripper` is
   now a hardware device, `ai.intrinsic.rebot_b601_rs_gripper`: its scene
   object (renamed `..._gripper_scene_object`) plus intrinsic-core's
   `pinch_gripper_realtime_control_service`, which OMTS builds from source.
   The instance config `configs/rebot/gripper.instance.pbtxt` sets
   `hardware_device { service { service_config } }` with one grasp/release
   signal (`gripper_close`), a gripping-indicated signal (`gripper_holding`)
   and `is_default_closed: true` (finger joint 0 is closed). New
   `PinchGripper` adapter (`src/hardware/gripper.py`, `gripper.type: pinch`)
   and a `pinch` type in `//tools/gripper:control_gripper`. **Demo:**
   `control_gripper --gripper_type=pinch --action=open|close` moved both
   Gazebo fingers from ±0.1 mm to ±50.1 mm and back.
2. **1d-ii: a grasp holds the part.** `rebot_pick_place.py` opens the gripper
   above the part, descends, grasps, attaches, carries, releases, then
   detaches. Grasp frames dropped from z 0.05 to 0.01, so the fingertips close
   over the lower 20 mm of the part (open gap is 100 mm, finger length about
   50 mm). The `(gripper, part)` exclusion already covers the finger links.
   **Demo:** sampling `/world/default/pose/info` during a cycle, the fingers
   closed to ±22 mm on the part, which rose to z 0.12, moved A→B, landed at
   z 0.015, and came back to A.
3. **1d-iii: full cycle in Gazebo and RViz.** After each detach, a new
   `Robot.build_place_object_at_frame_task` (`update_world`) snaps the belief
   part onto the destination's rest frame (`part_a_rest` / `part_b_rest`).
   **Demo:**
   `bazel run //:rebot_demo -- --address=localhost:17080 --num_cycles=3`;
   afterwards Gazebo has the part at (0.300, −0.121, 0.015) and the belief
   world at (0.300, −0.120, 0.015). Without the snap, three cycles left the
   belief part 6 mm high.

Learned:

* **A redeploy does not rebuild Gazebo's world; a simulation reset does.**
  After adding the gripper device, Gazebo kept the old per-joint controllers
  until `solution.simulator.reset()`. Reset after deploys that change
  devices or object poses:
  `bazel run //tools/world:apply_scene_updates -- --address=localhost:17080 --files --reset_sim`
  (`--files` with no paths resets without applying updates).
* **The gripper service needs a gripping-indicated signal**, or it exits with
  "GrippingIndicated Config not set". It enables itself on startup; no enable
  skill is needed.
* **Hardware-device instance configs go in the `config` attribute.**
  `service_config` generates a plain `service {}` block, which a hardware
  device ignores. The `config` file avoids depending on the service's config
  proto, which intrinsic-core keeps internal.
* **`control_pinch_gripper` also moves the belief-world fingers**, to their
  lower limit on grasp and upper limit on release, so RViz shows the gripper
  opening and closing.
* **The step 1c commit had a failing test:** the tree had lost the
  part-to-ground exclusion that the test (and the planner) expect. Step 1d
  restores it.
* **`control_pinch_gripper` returns before the fingers stop.** It only sends
  the GPIO command, so the arm started lifting while the fingers were still
  closing. `PinchGripper` now follows each grasp and release with a dwell
  (`GripperConfig.settle_seconds`, default 1.5 s): a full stroke takes 0.45 s
  in Gazebo, and the part is welded 0.5 s after contact. Measured after the
  fix: the fingers stop on the part, then the part rises 1.5 s later. On real
  hardware, waiting for the gripping-indicated signal would be better than a
  fixed dwell.
* **The demo runs slower** (one A→B→A cycle in 27 s): the reBot's application
  limits, which the planner uses, are now 0.5 rad/s (joints 1–3), 0.75 rad/s
  (joints 4–6) and 3 rad/s², down from 1–1.5 rad/s and 8 rad/s². They are
  simulation placeholders; jogging is slower too.
* **The arm starts and ends folded at `home` with the gripper closed**, the
  reBot's standard resting state; the initial joint positions were `ready`
  before. A finite demo run ends by closing the gripper above A (clear of the
  released part) and folding back to `home`.
* **A redeploy or simulation reset keeps the arm's live pose.** Changing the
  initial joints updated `init_world`, but the belief and simulated worlds
  kept the arm at `ready`, because the reset rebuilds Gazebo from the belief
  world. `rebot_demo` now runs with `start_from_world_state=INITIAL` (flag
  `--from_initial_world`, default true), which resets both worlds to
  `init_world` first, rebuilds Gazebo's gripper, and puts the part back at A.
  So every run starts from the same state, even after a failed one.

Milestone 1 is done at the step 1d demo.

### Step 2a: The printer is in the cell

**Status: done (2026-10-23).** Deployed and run live in local simulation: two
A→B→A cycles in 71 s, and Gazebo has the part back at A, flat, within 1 mm.

* `//:rebot_solution` now deploys the stand-in printer model
  (`models/printer`, from the `omts` cell rework) in front of the reBot,
  placed by `configs/rebot/printer.updates.pbtxt`. Its open front faces the
  robot (yaw −90°), the spool stack is on the robot's left, and the bed centre
  is at x = 0.36 m, z = 0.0895 m.
* A and B are on opposite sides of the robot. A is on the ground behind it,
  0.30 m out at 145° from the printer's direction, where the part starts; B is
  the centre of the printer's bed.
* **One tilted grasp for both ends.** The tool is pitched 35° about the jaw
  axis, its approach leaning away from the robot along the part's x axis, and
  each rest pose's x axis points away from the robot (A's is yawed 145°). The
  grasp is therefore the same relative to the part at A and B, and the part is
  always set down flat. Pre-grasps back off along the approach axis (0.08 m
  at A, 0.06 m at B), so the descents follow the fingers.
* **The arm rests at a new `park_left` configuration**: the folded `home`
  turned 90° to the robot's left. The cell starts the arm there
  (`configs/rebot/scene.updates.pbtxt`), and the tree folds back to it
  (`rest_configuration`, default `home`). The step 1b demo frames
  `demo_a`/`demo_b` moved to the robot's left too, at 105° and 125°.
* The tree excludes the part against whatever it rests on at each end: the
  ground at A, the printer at B (`_SUPPORT_OBJECTS` in
  `src/behaviors/rebot_pick_place.py`).
* The printer replaces the wall obstacle from `1c9db21`, whose placement was
  inside it; the wall model and placement are removed.
* **Demo:** deploy and run as in [`REBOT_DEMO.md`](REBOT_DEMO.md): the reBot
  carries the part from behind it into the printer and back.

Learned (each item cost one failed live run):

* **`joint1` turns only ±160°, so straight behind the robot is unreachable.**
  Offline IK found contorted solutions there that ignore self-collision; the
  planner found none. A sits at 145°, which keeps about 0.27 rad of `joint1`
  margin.
* **`home` reaches into anything in front of the robot.** Folded, the tool is
  at (0.30, 0, 0.23), inside the printer's front opening, and the first move
  out clipped the printer's front edge. Hence `park_left`.
* **Straight down cannot reach into the printer.** At 0.36 m out the planner
  found no top-down IK above 0.15 m, and at 0.15 m its only solutions put the
  forearm (`link3`) into the printer's top, which starts at z = 0.45 m. Exact
  top-down came from the step 1b frames, not from any requirement; section 6.1
  had already suggested allowing tilt. Following the planner's elbow-up branch
  offline, B's pre-grasp clears the top only from about 25° of tilt, by 3.2 cm
  at 35°.
* **Offline IK is a guide, not a check.** FK from the generated SDF matches
  `ready` exactly, but numeric IK with random seeds finds branches the
  planner never returns, and the scan ignored self-collision. Scoring the
  branch the planner actually reported (from its error message) is what
  predicted the live result. Confirm frames live.
* **Placement.** The bed centre at 0.36 m leaves about 7 cm between the robot
  base (radius 0.12 m) and the printer's front edge (x = 0.146 m). The open
  fingertips clear the bed by 1 cm at B's grasp.
* **Gazebo's part yaw drifts slowly**: 145° → 148.6° over two cycles (four
  grasps and places), with position within 1 mm. The belief world snaps the
  part to its rest frame after each place; Gazebo does not.

### Step 2b: The fingers release the part cleanly

**Status: done (2026-10-26).** Run live in local simulation with Gazebo's
part and finger poses recorded through one cycle.

* Watching step 2a's demo, the part was set down off-centre on the bed and
  the next grasp shoved it back. Recorded in Gazebo: at the release on the
  bed, the part slid 17 mm with the left finger link (the robot's right),
  lifted 0.7 mm and turned 0.9°, while that finger stalled at 39 of 50 mm for
  1 s; then the part dropped free, off-centre.
* **Fix:** the fingers now collide as boxes. `//tools/models:urdf_to_sdf`
  gained `--collision_boxes` (a JSON of boxes per link, in the link frame,
  replacing that link's collision meshes), and the gripper was regenerated
  with `models/rebot_b601_rs_gripper/finger_collision_boxes.json`. It first
  had three boxes per finger; they are now a stack of 19 fitted slice by slice
  to the URDF's full-resolution finger mesh, which tapers to a near point
  (tip box 3 × 2 mm; within 1.6 mm of the surface along the pad). The 8 mm
  vertex clustering had blunted the finger (a 12 mm wide tip; the real tip
  widens from under 2 mm). Inner faces are the pads; the racks, inside the
  gripper body, have no collision.
* **Result:** the release on the bed moves the part 0.1 mm (was 17 mm), the
  fingers open fully in 0.48 s, and after a full A→B→A cycle the part is back
  at A within 0.1 mm and 0.02°.

Learned:

* **Gazebo doesn't collide with our meshes as written.** Intrinsic's world
  conversion gives every mesh collision `optimization='convex_decomposition'`
  (up to 32 convex hulls). On the coarse (8 mm clustered) finger meshes, the
  hulls bridged the pad and the rack, so the fingers stopped 1.75 mm short of
  a part (a 43.5 mm gap on 40 mm), and the tilted fingers' sloped hull faces
  caught the part. Read the generated world
  (`/world/default/generate_world_sdf`, section 1b) to see what Gazebo uses.
* **It was not the weld.** The plugin welds the part to one finger link (the
  first with collision, chosen arbitrarily) and removes the weld 2–4 ms after
  the release command, before the fingers move. The drag was contact.
* **The simulated fingers are weak.** Without gains in the SDF, the plugin
  derives critically damped PD gains from the finger's mass (0.075 kg →
  kp = 16.9 N/m, kd = 2.26), about 0.3 N of squeeze. A finger stalls against
  anything that holds the part with more than that, and the plugin's
  "stopped" check (first finger only, 0.01 mm per step) then fires.
* **Grasp B can still sit about 1.3 mm off-centre** (fingers at 21.3/18.6 mm),
  well inside what the fingers correct. Not chased further.
* **`bed_frame` is 6 mm off the printer's visual bed.** The GLB's bed plate is
  centred at printer (0.000, +0.0007, 0.0895); `bed_frame` is at
  (0.006, −0.001, 0.0895). B follows `bed_frame`, so it sits 6 mm to the
  robot's right of the visual centre. Fix in the model or the placement; open.

---

## 5b. Milestone 2: The reBot Locates the Print by Perception

Goal: the arm finds the part on the bed with the wrist camera alone and picks
it, running OMTS's own app (`omts_app`) with the existing perception pipeline.
Precision is secondary; no force sensing. Decisions in 3.3. Deviations from
the OMTS design are marked **Flag**.

### Step 3a: The camera is on the wrist and captures images

**Status: done (2026-10-28).** Deployed to the local cluster in sim. At `view`,
`capture_images` returns RGB and depth with the part on the bed in both, and
the step 2a demo still runs two cycles with the camera mounted.

* `rebot_solution` reuses `omts_solution`'s `orbbec_camera` and
  `orbbec_gemini_driver` instances unchanged, plus the `capture_images` skill.
  In sim the camera service proxies to Gazebo's camera plugin, so nothing else
  is needed.
* `configs/rebot/orbbec_gemini.updates.pbtxt` mounts the camera on the
  wrist, on the flange like `configs/omts/`: 7.6 cm out along the flange axis
  (OMTS: 7.8 cm), 7 cm off it, looking parallel to the tool axis (no tilt),
  with its baseline along the jaw axis. This step put it on the gripper's -x
  side, below the gripper in the tilted grasps and at `view`; step 3c moved
  it to the +x side, above, for the 60° grasp.
* **The mount pose is our guess, not a reBot part.** Only the `flange`
  frame comes from Seeed's model. No bracket exists for it, and the wrist's
  mounting points and cable routing are unchecked. Revisit when there is a
  real bracket; `view` depends on it.
* **Flag:** no mount model; the camera is attached directly (OMTS's
  `camera_mount` fits the UR flange).
* `view` (in `configs/rebot/scene.updates.pbtxt`) points the tool 60° down
  into the printer with its usual roll, so the camera hangs below the gripper
  outside the printer's front, 0.38 m from the bed centre, looking straight
  in. The whole bed has depth.
* **The printer moved 10 cm further out** (bed centre at x = 0.46, B's frames
  with it). With the bed at 0.36 m, no reachable view put the camera further
  than 0.30 m from the bed centre, which left about the near half of the bed
  inside the depth sensor's near clip. The step 2a demo still runs two
  cycles.
* First version (2026-10-27): camera on the gripper's upper side, tilted 20°
  in, `view` looking 40° down from just inside the printer. Moved under the
  wrist on 2026-10-28, as originally asked; see below.

Learned:

* **The view pose is tightly constrained.** The depth sensor's near clip is
  0.25 m and the printer's top is closed, so the camera must look in from the
  front at an angle. From further back or from the sides the reBot cannot
  reach the pose, and from the front corners the camera body hits a post.
  With the bed at 0.36 m from the base, the best view looked in from 0.30 m
  and lost about the near half of the bed to the near clip.
* **The camera, not the grasp, sets how close the printer can be.** At 0.36 m
  the bed was well within the arm's reach and the grasps planned fine; what
  failed was seeing it. The depth sensor needs 0.25 m to the bed, and the arm
  cannot hold the camera far enough back while it looks in, because that pose
  folds the gripper back toward its own base. So the minimum distance from the
  arm to the printer comes from the camera's near clip and view, not from IK.
  Place the arm for the view first, then check the grasps.
* **How far the printer can sit from the reBot** (offline, 35° grasp): views
  improve the further it is (5 cm out: 93% of the bed has depth; 10 cm: all
  of it). The tilted grasp reaches about 0.62 m from the base, so beyond 15 cm
  out the bed's far half is out of reach, and beyond 25 cm its centre. 10 cm
  keeps margin at the far edge.
* **Above or below the gripper is not a property of the mount.** A mount on
  the other side is the same mount turned 180° about the tool axis; the
  gripper is symmetric and joint 6 turns ±180°. Which side faces down is set by
  the tool's roll in each pose. We keep the usual roll (no wrist roll-over,
  which could hit joint 6's limit) and put the camera on the side that is
  then below.
* **The camera's tight spots are the bed at the grasps and the joint-5
  motor.** Offline checks with the links' collision meshes over the full
  joint ranges: the camera clears the bed and part by about 3 cm at the A and
  B grasps, the joint-5 motor (on link4) by 2.2 cm at worst, and link3, link5
  and link6 by 3 cm or more. Mounting the camera 12 cm back from the
  fingertips instead of 9 makes it hit the joint-5 motor; 7 cm gives 4 cm of
  room for a bracket. It touches link2 only when the arm is folded fully back.
* **No tilt toward the tool axis works only at a low view angle.** With the
  camera below the gripper and looking parallel to the tool, reachable views
  that clear the printer look in about 60° from vertical; tilting the camera
  in (20-40°) leaves almost none.
* **"No IK" does not say why.** The planner reports the same error for an
  unreachable pose and for one whose only solutions collide; the first
  candidate failed because the camera met the front-left post. Picking the
  pose took offline FK/IK plus a rough clearance check against the printer's
  boxes (scratch code, not in the repo). The OMTS route would be dragging the
  frame in RViz (`//tools/world:edit_frames_rviz`) and retrying.
* **No tool shows a capture.** OMTS has no capture-and-view tool; the demo
  images came from listening to Gazebo's camera topics (sim only) while the
  skill ran. The Gazebo GUI's image display shows the same topics. Captures
  are triggered, so the topics publish only when the skill runs.
* **The device config is OMTS's lab camera.** Its serial number only matters
  on hardware, where the reBot gets its own config.
* **Payload:** the camera model weighs 0.22 kg; check against the reBot's
  payload before hardware.

### Step 3b: The pose estimator finds the part

**Status: done (2026-10-28).** Deployed to the local cluster in sim. From
`view`, `run_pose_estimation` finds the part on the bed with score 0.999, 0.5
mm from its true position and within 0.1° of its orientation (modulo the box's
quarter turns). How to set up, deploy, register and run it is in
[`REBOT_OMTS_APP.md`](REBOT_OMTS_APP.md) (quick start steps 2 to 4, and debugging).

* `rebot_solution` adds `nvidia_pose_estimator_service`, `ioc_train_service`
  (omts_solution's instance) and the `estimate_pose_multi_view` skill. The
  estimator for `ai.intrinsic.rebot_printed_part` is registered with
  Intrinsic Core's `register_using_ioc_train_service` and the prompt "cube".
  Only the registration is new: FoundationPose fits the registered object's
  exact model, and OMTS's raw-stock registration does not match the part.
* **The model assets ride in the solution, behind `--//:perception_models`**
  (off by default). A deploy uninstalls every asset the solution does not
  declare, so the three model Data assets installed with `inctl` (as the
  `nvidia_pose_estimator` README says) were gone after the next deploy and the
  service failed with "foundationpose_models not found". Declaring them in
  the solution fixes that, but the SAM 3 target only analyzes when Bazel
  knows where its export is (`--repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR`),
  which CI and fresh machines do not have; hence the flag. Use the
  `<name>_bundle` targets for FoundationPose and FoundationStereo; the plain
  names are only the bundle files.
* **Flag: the reBot has its own pose estimator instance**, with
  `configs/rebot/nvidia_pose_estimator_config.textproto`: Intrinsic's default
  config with the FoundationPose refinement batch cut from 42 to 14. With the
  default, the first estimate ran out of GPU memory on the 16 GB laptop GPU
  ("Failed to create TensorRT execution context").

Learned:

* **OMTS's perception needs a gated model.** The service starts only once its
  three model assets are present: FoundationPose and FoundationStereo, which
  Bazel downloads, and SAM 3, which it cannot. `facebook/sam3` is gated with
  manual approval on HuggingFace, so each user must request access, log in
  (`hf auth login`) and run Intrinsic's export script on a GPU (3.3 GB of
  ONNX). Nothing in `intrinsic-core`'s guides avoids this.
* **The export script needs Python 3.12 or older.** It pins `numpy<2`, which
  has no packages for the system's Python 3.14, so its environment failed to
  build. Creating the environment with Bazel's Python 3.12 and passing it as
  `--venv-dir` works.
* **GPU memory is the pipeline's tightest limit, and the service config
  barely reaches it.** Measured on the 16 GB laptop GPU (sim, `nvidia-smi`
  every 0.1 s): 11.1 GB with the models loaded and idle; each estimate then
  steps to 15.3 GB for about a second and back. That leaves about 1 GB, with
  nothing else on the GPU. Where it goes:
  * SAM 3's engines are built in full 32-bit precision, the same size as the
    ONNX: vision encoder 1.8 GB, text encoder 1.4 GB, decoders 0.26 GB. Its
    input is fixed at 1008 x 1008 by the export.
  * Each estimate allocates FoundationPose's TensorRT working memory: the
    scoring network always runs all 252 hypotheses in one batch (3.35 GB at
    the default refinement batch, which ran out of memory), plus refinement in
    chunks of `batch_size`.
  * Everything stays loaded after warm-up by design; there is no setting to
    load models on demand.
  * FoundationStereo is not loaded with hardware depth, which the config
    already uses.
* **Minimum GPU memory (from these measurements, no further tests): 16 GB**
  dedicated, with the batch lowered to 14 and the GPU otherwise idle (15.3 GB
  peak). Intrinsic's default config needs more than 16.4 GB (roughly 17 GB
  from the failed allocation). Recommended: 24 GB. Jetson: 32 GB or more,
  since memory is shared with the OS and the rest of the cell. Caveats: one
  GPU (RTX 4090 Laptop, x86, TensorRT TF32), one registered part, one
  estimate at a time; up to four detections did not raise the peak, but
  several registered parts or a full plate are untested; Gazebo or a camera
  driver sharing the GPU comes on top.
* **Only `foundation_pose.batch_size` changes the peak.** The service builds
  FoundationPose with the image size and `batch_size` only, so the library's
  hypothesis count and precision stay at its defaults (252, TF32), although
  the library supports both (`RuntimeConfig.n_hypotheses`,
  `tensorrt_precision=FP16`). Setting `n_hypotheses: 126` changed the guesses
  generated but not the scoring engine (still `score_tf32_b252`; the peak went
  15.30 -> 15.24 GB), so it is back at the default. Lowering it, FP16 engines,
  or dropping the text encoder once a prompt is cached would need changes in
  Intrinsic's service.
* **More detections cost time, not memory.** At the registration's 0.15
  confidence threshold SAM 3 passed four candidates (the part and three false
  positives) and an estimate took 5.9 s; registered at 0.5, only the part
  passed (SAM 3 scored it 0.58) and it took 1.9 s, same pose, same 15.3 GB
  peak. The service caches each estimator's threshold, so re-registering under
  the same id does not change it until the service restarts; use a new id.
* **Stale engine plans override settings.** The service picks a cached plan
  by filename prefix, so after a setting changes the old plan keeps being used
  (two refinement plans, `b14` and `b42`, were cached). Clearing it means
  deleting the plans inside the pod and restarting it.
* **The registration does not survive a deploy either.** It is saved as a
  Data asset, so register again after every deploy (about a minute).
* **The first warm-up is slow, later ones are not.** The service builds its
  TensorRT engines on first start (201 s); after a redeploy it was ready in
  18 s.
* **Weak false positives come back too.** Besides the part (0.999), two
  detections elsewhere in the scene scored 0.36 and 0.28, above the
  registration's 0.15 threshold. Step 3c must use the best detection, or
  raise the threshold.
* **Sim accuracy is an upper bound.** The images are clean renders with exact
  depth, the camera pose is exact, and the part is a plain cube; expect worse
  on hardware.
* **The original machine ran the older pipeline.** OMTS switched to
  `nvidia_pose_estimator_service` upstream in #161 (2026-10-22). Before that
  it used Intrinsic Core's `ioc_pose_estimator` on Triton, with an RF-DETR
  segmentation model from OMTS's GitHub release and FoundationPose weights
  from NGC, all fetched by Bazel with no gate. Restoring it would avoid SAM 3
  but re-add code current OMTS removed (`git show 29635ca^`); not needed now
  that SAM 3 works.

### Step 3c: `omts_app` runs the cell from perception

**Status: done (2026-10-29).** Run live in local simulation: OMTS's own app
(`omts_app --config=configs/rebot/app_config.yaml --num_cycles=3`) ran two
consecutive three-cycle runs successfully, about 50 s per cycle. Each cycle
finds the part on the bed from `view`, picks it with a 35° tilted grasp, sets
it down at A and picks it up again, then returns it to the bed at a random
offset, so every pick after the first is located by perception alone. How to
run it is the quick start in [`REBOT_OMTS_APP.md`](REBOT_OMTS_APP.md).

* `configs/rebot/app_config.yaml`: no machine, pinch gripper, perception
  infeed, `cuboid_center` with the new tilt and symmetry options, the printer
  as the enclosure, `view` as the transit frame, and a return shift of 4 x 4
  cm and ±10° around the bed centre.
* **No machine still means a placement.** OMTS's load and unload subtrees run
  without a machine too: they set the part down at the "machine" frames and
  pick it up again, skipping only door, vise and cycle actions (the plan had
  assumed pick then return). The reBot's machine frames are A, from the step
  2a grasp, in `configs/rebot/scene.updates.pbtxt`, which turns the cycle into
  the printer-tending round trip. The frame config test checks them again; it
  was briefly loosened on the wrong assumption.
* The pose estimator is registered at confidence 0.5 as
  `ai.intrinsic.rebot_printed_part_estimator`: the vision adapter uses the
  first estimate (`estimates[0]`), and at 0.15 the printer's toolhead came
  back first once.

* **Printer moved 10 cm further out, grasp tilted 60°, camera on top
  (2026-10-30).** For more clearance reaching into the printer, the bed
  centre is now at x = 0.56. At 35° the bed's far edge is out of reach there,
  so the grasp tilts 60° from vertical (`grasp.approach_tilt_degrees`). With
  the camera below the gripper, anything past about 50° put it into the bed
  (offline: 6 mm clear at 50°, 15 mm into the bed at 60°), and rolling the
  tool to lift it needs the wrist roll past ±180°. So the camera moved to the
  gripper's upper side (same offsets, `x: 0.07`): about 10 cm clear of the
  bed at the grasps. `view` moved to 0.38 m from the bed centre with the
  camera above the gripper, and A to 0.45 m at 130° with its frames
  recomputed for 60° (joints at least 0.21 rad from their limits at the
  pre-place pose; at 0.30 m there is no IK). Three cycles ran successfully in
  simulation.

OMTS changes, all defaulting to the old behaviour (**Flag**):

* **`grasp.approach_tilt_degrees`** (`cuboid_center`): pitches the grasp about
  the jaw axis so the approach leans away from the robot base, with the
  pre-grasp backed off along it. Needed because straight down cannot reach the
  bed at 0.46 m (offline: only the bed's near edge, barely, and no
  pre-grasp). With it, the computed grasp at the bed centre matched the step
  2a B frame exactly.
* **`grasp.yaw_symmetry_degrees`** (180 or 90): with 90, a tilted grasp may
  take the other pair of faces of a square part. FoundationPose returns any of
  a cube's equivalent orientations, so the long-axis rule leaned the first
  tilted grasp sideways, out of reach.
* **`robot.force_sensing`**: `false` replaces compliant touchdowns with linear
  moves to the seated pose. OMTS's existing runtime fallback could not help:
  `move_to_contact` fails while the tree is built, because no robot resource
  has a force-torque sensor to bind to.
* **Return placement keeps the pre-grasp offset.** `randomize_placement_frame`
  put the pre-grasp straight above the grasp; it now shifts the grasp and
  keeps the pre-grasp's offset, rotated with it (unchanged for vertical
  grasps).
* **The pick approach excludes workpiece<->enclosure contact.** Perception
  puts the part at its estimated pose, a fraction of a millimetre inside the
  bed, and the planner rejected the starting state.
* **`cycle.place_press_meters`**: without force sensing, the set-down moves
  (machine load and infeed return) go this far past the place pose along the
  approach, pressing the part onto its support before release, as a
  force-controlled touchdown would. Grasps are unaffected.
* **`cycle.workpiece_support_objects`**: objects the part rests on besides the
  enclosure (`rebot_ground` at A); their contact with the part is excluded
  wherever the enclosure's is, so the press is not a collision.

Learned:

* **A failed run leaves the part attached.** The app does not reset the world;
  if a run stops between attach and detach, the part stays a child of the arm,
  and later runs fail with collisions or "no path". Reparenting it to `root`
  fixes it (`REBOT_OMTS_APP.md`, quick start step 5).
* **Long swings near the printer need a waypoint.** One three-cycle run failed
  when a planned trajectory failed validation (link4 against the printer's
  base). Blending through `view` (`frames.transit_frame`) fixed it in the next
  two runs.
* **An unsupported part rides out with a finger.** Released even 1 mm above
  its support, the part often moved with one finger as the gripper opened:
  9.7, 30.1, 0.4, 30.1 and 30.1 mm at A in five recorded cycles (30 mm is a
  finger's full travel), while releases pressed onto the bed stayed put. It
  is intermittent, which is why the first single-cycle recordings missed it.
  Pressing the part onto its support before opening fixes it: with
  `cycle.place_press_meters: 0.003` all ten releases in five recorded cycles
  moved 0.3 mm or less (pressed 2.3 mm into the ground at A, 1.5 mm into the
  bed). Pressing in A's place pose itself does not work: the re-grasp there
  uses the same pose, so the part then sat lower in the gripper and hung
  above the bed on return (one 28.8 mm drag there). The gripper plugin's
  "stopped moving and failed to reach the commanded position" warning right
  after a release is a false alarm; it fires before the fingers move.
* **Still open:** the tilt follows the part's long axis, so an elongated part
  lying across the line to the robot would lean sideways (later work); the
  enclosure setting also excludes gripper<->printer while placing on the bed,
  broader than the demo's part<->printer.

### Step 3c-2: The Prusa Core One replaces the stand-in printer

**Status: done (2026-10-30).** Three `omts_app` cycles pass in simulation
with the Prusa Core One model (`models/printer`, from `feat/printer-sdf`).

* **Printer** (`configs/rebot/printer.updates.pbtxt`): turned yaw +90° so its
  front faces the arm, bed centre at x = 0.56. The bed top is at z = 0.1434,
  so the part (z = 0.1584), `view` and `vision.min_safe_z` (0.13) moved with
  it.
* **Grasp tilted 75°** (`grasp.approach_tilt_degrees`). At 60° the top of the
  wrist (link4) hits the Prusa's front rail (z 0.37–0.40) at the pre-grasp.
  At 75° the arm and camera clear the printer by at least 3.4 cm over the
  return area, with joints at least 0.61 rad from their limits.
* **`view`** has the camera 0.36 m from the bed centre at 60° elevation; it
  sees all four bed corners, and the pose estimator finds the part there
  (score 0.999, 0.36 m straight ahead).
* **A** moved out to 0.55 m at 130°, with its frames recomputed for 75°. At
  0.45 m the pre-place pose has no IK at this tilt; from 0.50 m it does, and
  at 0.55 m the joints stay at least 0.37 rad from their limits.
* **Press 6 mm** (`cycle.place_press_meters`). The press runs along the
  tilted approach, so its downward part is the press times cos(tilt): the
  3 mm that worked at 60° (1.5 mm down) is only 0.8 mm at 75°, and the part
  rode out with a finger again.
* **Return shift ±1 cm and ±5°** (was ±2 cm and ±10°). The gripper box is
  18 cm across the jaws, and the Prusa's internal towers leave about 25 cm.
  Offline, the gripper clears them by 0.7 cm at ±1 cm and ±5°, and hits one
  at ±2 cm and ±10° (one run failed that way).

Learned:

* **Check every arm link, not just the tool, against a new printer.** The
  first offline check covered the gripper and camera and passed; the run then
  failed on link4. [`research/tools/`](tools/) has the offline checks used
  here: `grasp_clearance` and `config_clearance` sample each link's collision
  mesh against the printer's boxes.
* **The fingers are two independent actuators in simulation.** Seeed's URDF,
  and so our SDF, has two prismatic finger joints with no coupling, while the
  real gripper drives both from one actuator. Intrinsic's scene object
  conversion drops `<mimic>` (Gazebo and Bullet support it), and the gripper
  plugin runs one PD controller per finger joint. Under contact the fingers
  come apart: they drift while a grasp rests on the bed and snap back when
  the arm lifts, and at release one finger can stay on the part or drag it.
  This is the likely cause of the release drag found in step 3c; the press
  remains the workaround. Feature request: question 4.1.8.
* **Weaker fingers don't fix the release.** The plugin derives its gains from
  finger mass (about 0.3 N of squeeze). With the finger mass quartered (an
  uncommitted experiment, about 0.08 N), part drift at release fell from
  0.7–2.8 mm to 0.2–0.9 mm over six releases without the press, but one
  finger then stayed on the part for 0.8–1.8 s in four of them. Whichever is
  lighter, part or finger, gets dragged. Reverted.
* **Finger speed and force are fixed in simulation.** The plugin counts a
  grasp as done, and welds, on the first 1 ms step where the first finger
  moves less than 0.01 mm. From rest that needs about 10 m/s², which today's
  closing force (0.85 N on 75 g) barely gives, so a lower joint effort or a
  slower controller would end grasps before the fingers close. The response
  rate is a constant in Intrinsic's code (15 rad/s), and the SDF velocity
  limit is not enforced on these force-driven joints (the fingers reach
  0.3 m/s against 0.243).
* **Prusa model notes:** its `bed_joint` was prismatic along Y, while a Core
  One's bed moves along Z; it is now `fixed` in the SDF (nothing moves the
  bed; a Z joint is later work). `frame.obj` is a 29 MB
  plain file. The same merge moved the `omts` cell's printer (z 1.02 to 1.0,
  yaw +90° to −90°), which these checks did not cover.

### Step 3d: Camera-to-robot calibration in sim (optional)

* Run OMTS's hand-eye calibration tools (Charuco board, calibration skills,
  `tools/README.md`) on the reBot in sim. Not needed for accuracy in sim; it
  rehearses the path the hardware will need.

### After milestone 2 (sketch, to be re-planned at each step)

* Place at A (an outfeed) instead of returning to the bed.
* Cross-check perception against the 3MF plate layout for confidence.
* Try the MoveIt grasp planner backend for non-cuboid parts.
* Move to hardware on a Jetson once ICON support for the arm is available.
* Printer adapter and per-job cycle.

Found during milestone 2, not yet planned:

* **Pick one part among several detections.** The vision adapter takes the
  first estimate (`estimates[0]`); the 0.5 confidence threshold keeps false
  positives out today, but a bed with several parts, or a part next to a
  look-alike, needs a choice (nearest, most confident, or matched to the
  plate layout).
* **Elongated parts.** Studied in step 4a: with `yaw_symmetry_degrees: 90`
  a long part lying across the line to the robot is gripped by its ends, not
  leaned sideways, while its length fits the jaws.
* **Drop the press before release** once the fingers are coupled in
  simulation (question 4.1.8). The press is a simulation workaround, and on
  hardware it may not be wanted.
* **The Prusa model's `bed_joint`:** it was prismatic along Y, while a Core
  One's bed moves along Z (step 3c-2); it is now `fixed` in the SDF. A
  prismatic Z joint is needed before the cell drives the bed.
* **Tight clearances in the Prusa.** The gripper spans most of the bed
  between the internal towers, so the return area is ±1 cm sideways and
  ±5°, and parts printed off-centre may be out of reach. Options: a narrower
  gripper; a horizontal grasp (approach along the bed, never tried); or
  moving the arm, whose placement is free.
* **A real camera bracket.** The mount pose is a guess (step 3a), and `view`
  and the tilt limits depend on it; check them again against a real bracket
  and its cable routing.
* **Offline checks don't model self-collision**, and only `cuboid_sweep`
  checks the ground at A ([`tools/README.md`](tools/README.md)); confirm
  changes near the ground in simulation.

## 5c. Milestone 3: More Graspable Geometries

Goal: know which printed parts the cell can pick, and widen the set. Starting
with cuboids under 100 mm a side, brute force: sweep sizes offline, then
confirm the boundaries in simulation.

### Step 4a: Which cuboids are graspable

**Status: done (2026-11-03).** Offline sweep of cuboids standing as printed
on the Prusa's bed, and trials in simulation with six test parts.

* **`research/tools/cuboid_sweep`** replays the grasp `omts_app` publishes
  for a cuboid at the bed centre and checks: fit between the open jaws (5 mm
  per side); the open fingers and gripper body against the part and printer
  on the approach; the closed fingers and body at the grasp and through the
  press back onto the bed; the same at A on the ground; and reach. It also
  reports the finger pad area on the gripped face.
* **Trials:** `models/test_cuboids/` holds five test cuboids, deployed with
  `//:rebot_solution` only under `--//:test_parts` and parked out of
  reach. `research/tools/part_trial` puts one on the bed and writes A's
  frames at its height and an `app_config` naming it. Register each part
  with the prompt "cube": "box" found nothing.

Results (75° tilt, yaw symmetry 90):

| Limit | Boundary | What sets it |
| --- | --- | --- |
| Height | at least 25 mm | The gripper body reaches the bed (or the ground at A) when the part is pressed down before release; 22 mm failed at A in simulation. |
| Width between the jaws | 90 mm with 5 mm per side; 95 mm worked in simulation | 100 mm maximum opening. |
| Turn on the bed | within ±14° of a grasp direction, any size | The gripper body or the open fingers hit the internal towers; 12° passed and 16° failed in simulation. |
| Reach | not limiting at the bed centre | |

| Part (mm) | Yaw | Simulation |
| --- | --- | --- |
| 40×40×22, 40×40×20 | 0° | Picked; then the gripper body hit the ground at A during the press. |
| 80×20×40, 95×20×40 | 90° | Picked by their ends and returned. |
| 40×40×40 | 12° / 16° | Passed / gripper body hit a tower. |

Learned:

* **Elongated parts don't lean sideways with yaw symmetry 90.** The grasp
  turns a quarter and grips the ends instead, as long as the length fits the
  jaws. With symmetry 180 the lean goes sideways and the open fingers hit a
  tower, as step 3c warned.
* **Thin parts are held by the fingertips only.** `cuboid_center` puts the
  fingertips at the part's centre, so a part thin along the approach (the
  20 mm ends of the long parts) only meets the tapered tips, which narrow to
  about 3 × 2 mm. The weld in simulation holds anyway, so a pass there does
  not mean a real grip.
* **Deeper grasps raise the contact area.** Pushing the grasp 30 mm past
  the centre, horizontally along the approach, raised the smallest pad
  contact over the sweep from 93 to 365 mm² (median 207 to 777), and the
  long parts, the 40 mm cube and the default part passed in simulation that
  way. Pushing along the tilted approach instead lowers the gripper onto the
  bed. The limit is the gripper body, 73 mm behind the tips, reaching the
  part's near face: at 30 mm, 89 of 125 sizes still fit. **Stashed:** the
  option (`grasp.grasp_depth_meters`, a change to OMTS's config, vision
  adapter, pick and frame calculator) is in `git stash` on
  `rebot-grasp-target`. A's frames must include the same push
  (`a_frames --depth`).
* **The offline checks needed two fixes.** The gripper body's bounding box
  made them too strict (now its collision mesh), and they did not check A
  or the press before release (now both). Even so, the 20 mm part's pick
  passed in simulation where the sweep puts the body 1–2 mm into the bed, so
  treat the height limit as ±3 mm.

### Step 4b: A cylinder, with `cuboid_center`

**Status: done (2026-11-03).** A 30 mm × 60 mm cylinder
(`models/test_cylinders/`) in three orientations, with the grasp planner
unchanged. `research/tools/part_trial` (renamed from `cuboid_trial`) lays a
part on its side with `--lying`; the flag is now `--//:test_parts`. Register
with the prompt "cylinder".

| Orientation | Simulation | Grasp |
| --- | --- | --- |
| Lying, axis toward the robot | Passed | Across the diameter, leaning along the axis. |
| Lying, axis across | Passed | By the flat ends (60 mm between the jaws), like the long cuboids. |
| Standing | Failed: link4 against the printer | Turned 32°, past the ±14° limit. |

Learned:

* **A lying cylinder works with `cuboid_center`.** The calculator takes the
  model z axis (the cylinder's axis) as the long axis when model x points
  down, so the grasp is across the diameter or on the ends, chosen by the
  yaw symmetry as for cuboids.
* **A standing cylinder needs another rule.** It looks the same at any roll
  about its axis, so the pose estimate's x axis, and the grasp's direction
  with it, is arbitrary: up to ±45° off with yaw symmetry 90, against a ±14°
  limit in the Prusa. A round part should lean straight toward the robot,
  whatever its estimated roll.
* **Round parts roll in simulation before Gazebo welds them.** Intrinsic's
  simulator welds a free part to its support (`ObjectInteractionModerator`)
  only after 2 s at rest, a value set in the simulator asset's arguments
  that the solution cannot override, and a cylinder on its side rolls to the
  printer's wall first (3 of 5 resets). Dropping it from 5 mm or holding it
  with repeated `set_pose` calls did not stop it; a 1 mm flat along its
  underside, as a part printed lying down has, did (5 of 5).

### Steps 4c–4g: Plan grasps with MoveIt, on to a Benchy (planned 2026-11-04)

Goal: grasp a real print, a 3DBenchy, with OMTS's MoveIt grasp planner
(`grasp.planner: moveit`) instead of `cuboid_center`.

What OMTS's MoveIt support is, and what it is not:

* OMTS ships the client side: `grasp.planner: moveit` runs Intrinsic's
  `moveit_plan_grasp_skill` after perception, and the skill writes
  `root/grasp` and `root/pre_grasp`, which the rest of the pick reads
  unchanged (`third_party/intrinsic_moveit/README.md`).
  `moveit_plan_grasp_and_move --plan_only` plans without running the cycle.
* The skill calls a separate ROS 2 service, `moveit_planning_service` from
  [intrinsic-moveit](https://github.com/intrinsic-ai/intrinsic-moveit),
  built in a colcon workspace. Its launch file loads a MoveIt package named
  `robot_hardware_moveit_config`, which is the UR5e with a Hand-E, and its
  `flowstate_ros_bridge` settings name the UR's joints.
* **Grasp candidates come from the part's bounding box**
  (`generate_box_grasp_poses`): on chosen faces of the box, at a few turns
  about each face normal, approaching along the normal. Gripper-to-part
  collision is allowed, and candidates are ranked by motion cost. So MoveIt
  checks reach and collisions with the cell, not where the fingers meet the
  part's real shape. It does use the box's centre, not the mesh origin.
* **Approaches are straight down or horizontal**, never in between. Straight
  down cannot reach into the Prusa (step 3c). Offline (`cuboid_sweep --tilt
  90`), a horizontal grasp puts the gripper body, 82 mm tall, into the bed or
  the printer's base unless the part is about 80 mm tall or more; a 95 mm
  part passes, a Benchy (48 mm) and a 40 mm cube do not.

Decisions: the Benchy mesh is downloaded at build time and committed (its
license allows it); the reBot's MoveIt packages are an overlay named
`robot_hardware_moveit_config` in the colcon workspace; horizontal grasps on
tall parts come first, tilted grasps after.

* **4c. A Benchy in the cell, located with "boat".** **Done (2026-11-03).**
  `models/test_benchy/` is a 900-triangle low-poly Benchy (60 × 31 × 48 mm)
  in `--//:test_parts`. From `view`, registered with "toy boat", the pose
  estimate is within 0.4 mm and 0.3° of Gazebo's at yaws 0°, 45° and 90°.
  Learned:
  * **"boat" only works broadside.** Its first segmentation pass scores the
    Benchy 0.25 end-on and 0.42 at 45°, below the 0.5 threshold, and 0.67 to
    0.9 broadside. "toy boat" scores 0.78 or more at all three yaws, so it
    keeps the threshold; "boat" at 0.2 also works but invites false
    positives.
  * **The official mesh is too detailed for FoundationPose here.** Its
    225,706 triangles ran the 16 GB GPU out of memory (the service holds
    11 GB idle). Only the shape matters, so the low-poly model replaced it.
    3DBenchy is CC0 since 2025.
  * **Registration ignores the visual's pose.** The exported model (in the
    estimator pod's `/tmp/cad_models/`) is the mesh scaled to metres but
    without the SDF `<pose>`, so a mesh centred by an SDF offset is
    estimated at the mesh's own origin, here 12 cm off. A part's mesh must
    have its origin at the part's frame.
  * **The service caches exported models by estimator id**, in the pod,
    across deploys. After changing a part's mesh, restart
    `rs-nvidia-pose-estimator-service-0` or register under a new id.
* **4c-2. One prompt for any part, geometry picks.** **Done (2026-11-03).**
  Registered with the service's own fallback prompt, "object", at a
  confidence threshold of 0.1, the pose estimator found every part tried, with
  no part-specific wording:

  | Scene | Masks | Kept | FoundationPose | Best / next score |
  | --- | --- | --- | --- | --- |
  | Benchy alone, yaws 0°, 45°, 90° | 5 | 2 | 13 s | 0.999 / 0.011 |
  | Default 40×40×30 part | 4 | 2 | 10 s | 0.999 / 0.051 |
  | Cylinder, lying | 5 | 2 | 13 s | 0.994 / 0.010 |
  | 80×20×40 cuboid | 3 | 1 | 8 s | 0.999 / – |
  | Benchy and default part together, each estimator | 7 | 3 | 18 s | 0.997 / 0.050 |

  Every best estimate was the right part, within 0.5 mm of Gazebo's pose
  (the box sometimes upside down, which is equivalent for it). How it works:
  SAM 3 proposes every region it calls an object; FoundationPose fits the
  part's mesh to each; the service drops poor fits (`selection` in its
  config) and returns the rest sorted by FoundationPose's fit, so the app's
  first estimate is the region the mesh fits best. Learned:
  * **No prompt-free mode, but a broad prompt works.** The service always
    prompts SAM 3 (`nvidia_service_config.proto`); "object" with a low
    threshold hands the choice to the geometry. No code change: only the
    registration's prompt and threshold.
  * **The cost is time.** Every mask above the threshold gets its own pose
    search, about 2.6 s each on this GPU, with no cap: 8 to 18 s per
    estimate against about 1.2 s for one mask. GPU memory held with up to
    7 masks.
  * **Not yet tested:** real camera images, many parts on the bed, look-alike
    parts (geometry cannot tell two copies of one model apart), and whether
    the runner-up margin holds on real prints.
  * **"object" at 0.1 was the default briefly**, at about 61 s per cycle; see
    below for what replaced it.
  * **A higher threshold cannot cap the masks.** "object" always ranks the
    part first, but its score depends on the shape: the Benchy 0.57–0.69,
    the lying cylinder 0.36, the default box 0.31, the 80×20×40 cuboid 0.20,
    against 0.10–0.28 for the next region. At 0.5 only the Benchy was
    found; keeping every part needs a threshold under 0.2. The rank is what
    is stable, so a cap should keep the top N regions by score. The
    estimator has no such option: SAM 3's 200 queries are the only limit,
    and the survivors keep the decoder's order, unsorted.
  * **Other generic prompts are worse.** Scores of the best and next region
    in the first pass, with the part on the bed (Benchy end-on):

    | Part | "object" | "shape" | "stock" | "3D printed part" |
    | --- | --- | --- | --- | --- |
    | Benchy | 0.57 / 0.20 | 0.03 / 0.02 | 0.001 | 0.36 / 0.28 |
    | Default box | 0.31 / 0.14 | 0.05 / 0.02 | 0.001 | 0.49 / 0.33 |
    | Cylinder, lying | 0.36 / 0.15 | 0.02 / 0.01 | 0.001 | 0.74 / 0.35 |
    | 80×20×40 cuboid | 0.20 / 0.10 | 0.04 / 0.02 | 0.001 | 0.58 / 0.34 |
    | Regions over 0.1 | 3–5 | 0 | 0 | 13–16 |

    "shape" and "stock" find nothing: abstract words score near zero, while
    concrete shape names score high on their own shape ("cube" 0.93–0.98
    on the 40 mm cube, "cylinder" 0.98). SAM 3 ships no list of learned
    concepts; `bpe_simple_vocab_16e6.txt.gz` in the export is the text
    tokenizer's merge table. "3D printed part" scores the simple shapes higher
    than "object" does, but it also scores pieces of the printer at 0.28 to
    0.35, so it passes three to five times as many regions (more pose
    searches) with a thinner margin; the right part still won every time.
    "object" stays the default. Estimator ids must be lowercase ("3D" in an
    id is rejected).
  * **"object on a table" separates best.** `research/tools/prompt_sweep`
    scored 50 generic phrases offline on seven images (the Benchy at three
    yaws, the box, the lying cylinder, the cuboid, the Benchy beside the
    grid). "object on a table" ranked the part first everywhere with the
    highest worst-case score among such phrases (0.45, the cuboid; "object"
    0.20) and the widest worst-case margin (+0.19). At threshold 0.35 every
    part passes and each scene passes 1 to 3 regions, against 3 to 7 for
    "object" at 0.1; at 0.4, 1 to 2, but the cuboid clears it by only 0.05.
    "small object" scores parts higher but separates them poorly and lights
    up each grid cube (169 regions); "cube" alone passes 175 regions on the
    grid, the flood a dense scene can cause with a shape word.
  * **"object on a table" at 0.25 is now the cell's default**
    (`ai.intrinsic.rebot_printed_part_on_table_025` in `app_config.yaml`). On
    the cluster, confirmed at 0.25 in the service's log, the right part came
    first in all seven scenes (0.994 to 0.999, others 0.093 or less) within
    0.5 mm of Gazebo, with 1 to 3 regions, and three full cycles passed in
    165 s, about 55 s each, with 2 to 3 regions and 5 to 8 s of pose search per
    pick. A part scoring under 0.25 would not be found; the weakest so far
    scores 0.45.
  * **0.25 removes the noise from small regions.** With the grid in view and
    this prompt, 0.1 passed 27 regions (70 s of pose search, GPU memory steady
    at 15.3 GB; the Benchy still won, 0.997 / 0.017). The whole plate scores
    0.44 and single cubes 0.10 to 0.20, so 0.25 leaves 3 regions. Objects
    scoring above it, such as larger separate prints, would still each cost a
    pose search: a top-N cap (question 4.1.9) is what would bound that.
  * **Re-registering under an existing id keeps the old settings.** It reports
    success, and restarting the service does not help; a deploy removes the
    registration. Use a new id when changing a prompt or threshold.
  * **A dense grid did not flood the segmentation.** With
    `models/test_grid` (a 100 mm plate of 10 × 10 cubes, `part_trial
    --grid`) beside the part, the first pass still proposed 7 regions:
    SAM 3 takes the grid as one object. The right part won (0.997 / 0.021
    and 0.999 / 0.059), at about 20 s per estimate, peaking at 15.3 GB of
    the GPU's 16.4 GB, as without the grid. Separate, larger prints spread
    over the bed may behave differently; untested.
  * **`apply_scene_updates --files` with no file names applies nothing**; it
    only resets Gazebo to the current world. Restore the cell with
    `--setup rebot`, which applies the `configs/rebot/*.updates.pbtxt` files except
    the layout ones (`cube40`, `printer_door_test`) and the closed-door state
    (`printer_door_closed`). `test_parts.updates.pbtxt` is still applied; its
    rules for objects that are not deployed are skipped.
* **4d. MoveIt's planning service for the reBot, offline.** Build the
  intrinsic-moveit workspace (ROS 2 Lyrical). Write a reBot description from
  the URDF behind `models/rebot_b601_rs`, with the gripper and camera, and a
  MoveIt config with an arm group, a "hand" end-effector group and
  `tool_frame`, as the `robot_hardware_moveit_config` overlay. Demo: a grasp
  planned on a box in RViz with mock hardware.
* **4e. Horizontal grasps on a tall part, connected.** Configure the reBot
  cell's bridge (base frame, joint names), sync the scene into MoveIt, and
  plan on a 95 mm tall part (`test_cuboid_95x20x40` stood on end with
  `part_trial --lying`) with `--plan_only`, side faces only; then run one
  `omts_app` cycle with `planner: moveit` (add the skill to
  `//:rebot_solution`, and pre-create `grasp` and `pre_grasp`). Demo: a
  horizontal pick in simulation. A's frames assume the 75° grasp, so A may
  need its own frames for a horizontal one.
* **4f. Tilted grasps by tilting the box frame from OMTS.** Pass the box
  frame (`obj_t_obj_center`) and dimensions with the box pitched 75° about
  the jaw axis, so that a "face" approach comes in tilted, using parameters
  OMTS already passes to the skill. Demo: a tilted MoveIt grasp on a 40 mm
  part. If the service rejects it, file a feature request with
  intrinsic-moveit for sampled approach angles.
* **4g. The Benchy with MoveIt.** Run the cycle on the Benchy with the
  tilted box frame. Demo: a pick and return in simulation, and a look at
  where the fingers land on the hull.

Next:

* Decide on the grasp depth: restore the stashed option and pick a default
  per part, or derive it from the part's size (the calculator does not know
  the size today).
* Make the yaw symmetry a per-part choice: 90 suits square parts and lets
  long ones be gripped by their ends; 180 keeps long parts gripped across.
* A rule for round parts (standing cylinders): lean toward the robot
  regardless of the estimated roll.
* Other shapes: L-shapes, parts lying on another face.

---

## 5d. Cell parameters and the target library (2026-11-05)

`configs/rebot/cell_params.yaml` holds the printer's distance, the camera's offset
and the target, chosen from `configs/rebot/targets.yaml`. They apply at run time,
with no rebuild: `research/tools:configure_cell` checks them, writes a world
update and an `app_config`, and `apply_scene_updates --reset_sim` moves the cell.
Run guide: `research/REBOT_OMTS_APP.md`. Demo: the printer at 0.62 m with the
Benchy, and the camera at (0.09, -0.024, 0.10), each one full cycle.

What follows the parameters: the bed's position moves the target and the return
area. `view` keeps the camera where the committed `view` has it, relative to the
printer, so the image stays the same and only the arm's pose changes. A's frames
follow the target's height.

**Limits**, one parameter at a time, the others at their committed values, with
the default part. `cell_limits` is the offline sweep, with the worst of the
return area; the cycles are one run each, with a random return, so a pass near
the edge is not a guarantee. Use the left column.

| Parameter | Committed | Use (offline check passes) | Cycle passes | Cycle fails |
| --- | --- | --- | --- | --- |
| Printer distance (m) | 0.5895 | 0.44 to 0.76 | 0.44 to 0.78 | <= 0.42 (link3 on the printer, then no reach); >= 0.80 (no reach) |
| Camera x (m, flange) | 0.07 | 0.07 to 0.13 | 0.03 to 0.15 | 0.17 (camera on the front rail) |
| Camera y (m) | -0.024 | -0.044 to -0.004 | -0.064 to 0.036 | <= -0.084, >= 0.056 (camera on a tower) |
| Camera z (m) | 0.076 | 0.076 to 0.176 or more (end of the sweep) | 0.056, 0.176 | none found |

* **The mount's lower limits are not from the printer.** Below x = 0.07 the camera
  body overlaps the gripper's box, and below z = 0.076 it is under 1 cm from link4
  at some wrist angles. The cycle still passes there, because the planner does
  not check the camera against the arm it is mounted on. A passing cycle says
  nothing about these two; the gripper box is also larger than the gripper.
* **Not tested:** combinations (the printer near an edge with the camera moved),
  and targets other than the default part at the edges.
* **Registration does not depend on the cell.** It is per part: mesh, prompt and
  threshold. A deploy removes it, so run `register.sh` once per deploy, per target
  (4 s for one part once built); moving the printer or camera does not need it.
  After changing a part's mesh, restart the pose estimator's pod, which caches by
  id.

---

## 5e. Outfeed line: a line of finished parts on the robot's right (planned 2026-11-24)

**Goal.** An outfeed area on the robot's right, reserved for releasing parts. After
each pick cycle the next free spot is the release target, so after a few cycles
all the printed parts stand in a line there. Today the cycle picks the part from
the bed, sets it down at A, picks it up and returns it to the bed.

**Decisions** (2026-11-24):

* **Parts:** several parts, one per cycle. N parts are in the sim, parked off to
  the side (`configure_cell`'s parked list), and the host puts the next one on the bed between cycles (a world
  update plus a Gazebo reset, as `configure_cell --apply` does). The tree stays
  one cycle per operation. A part created inside the tree is blocked: it needs a
  way to bring Gazebo up to the belief world, and we found none
  (`research/SIMULATOR_SYNC.md`).
* **Cycle shape:** drop A. Pick from the bed, carry the part to the parking spot,
  release, go back to `view`. The return to the bed and its random shift
  (`cycle.return_shift`) do not apply to a parked part.
* **Layout:** I choose, and check it with the existing reach checks.

**Offline reach check** (2026-11-24, `research/tools` `cell_checks`: 75° tilt,
the three place frames per spot as for A, joint margins, clearance from the
printer, camera height). The robot faces the printer along +x, so its right is -y.
Reachable spots (ok), by distance to the right and x:

| y \ x (m) | -0.2 | -0.1 | 0.0 | 0.1 | 0.2 | 0.3 | 0.4 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| -0.35 | X | X | X | X | X | X | ok |
| -0.40 | X | X | X | X | X | ok | ok |
| -0.45 | ok | X | X | X | ok | ok | ok |
| -0.50 | ok | ok | ok | ok | ok | ok | ok |
| -0.55 | ok | ok | ok | ok | ok | ok | ok |
| -0.60 | ok | ok | ok | ok | ok | ok | ok |

Every spot at y = -0.50 or further passes across the whole span, the same 0.5 m
limit as A. This table has the tool leaning away along each spot's bearing, so the
parts would fan out. **With the tool fixed at yaw -90° for every spot** (leaning
along -y, so each part is set down axis aligned, with its jaw axis along the line;
2026-11-24, `a_frames.frames(..., yaw=-90)`), the same check gives:

| y \ x (m) | -0.2 | -0.1 | 0.0 | 0.1 | 0.2 | 0.3 | 0.4 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| -0.45 | ok | ok | X | ok | ok | X | X |
| -0.50 | ok | ok | ok | ok | ok | ok | X |
| -0.55 | ok | ok | ok | ok | ok | ok | X |
| -0.60 | ok | ok | ok | ok | ok | ok | ok |

At y = -0.50 the line passes for x = -0.20 to 0.30, so the proposed one fits, with
spot 4 (x = 0.30) next to a failing x = 0.40. If that margin matters, shift the
line to x = -0.20 to 0.20. Not checked: the gripper against a part already in the
line.

**Proposed layout:** the outfeed line, along x at y = -0.50, five spots at x = -0.10 to 0.30,
10 cm apart. The part is 4 cm wide and the open gripper about 10 cm, so the spacing
is a judgement, not a measurement: confirm it in step 1 or 2 by placing next to a
parked part. Each spot has A's three frames (place, pre-place, approach), from the
`a_frames` maths.

**Two layouts, set in config** (2026-11-24). `configs/rebot/cell_params.yaml` has an
`outfeed` section: `layout` (`line` or `arc`), `count`, and each layout's numbers.
* **line:** spots along x at y = -0.50 from x = 0.30, stepping by -0.10 m, so 10 cm
  apart, the tool at yaw -90° for every spot, so each part is set down axis aligned.
* **arc:** spots on a circle of 0.50 m around the robot's base, from bearing
  -52°, stepping by -12° (a 10 cm chord), the tool leaning
  along each spot's bearing, so every part has the same distance from the robot
  and the same orientation relative to it.

The `outfeed` section also has `transit_rotation_degrees` (see the waypoint below).

**Order** (2026-11-24): spot 0 is the nearest to the printer and each next spot is
further from it, in both layouts (a negative `spacing` or `step`). The first runs
below (steps 1 and 2 and the arc fills) used the reverse, with spot 0 at x = -0.10
or bearing -100°: their coordinates are in that order. In the new order, on k3s,
`fill_outfeed --reset` with two parts ended at x 300.0 and 200.6 mm, y -505.7 and
-505.6 on the line, and at bearings -52.0° and -64.1° at radius 505.7 mm on the arc:
spot 0 nearest the printer, spot 1 one step further.

`ai.omts.configure_cell` has an `outfeed` group that creates or moves the spots'
frames (`outfeed_<k>_place`, `_preplace`, `_approach`) in the same update as the
rest of the cell, and `configure_cell` writes the matching `outfeed.spots` list
into `app_config.yaml`; `--outfeed_layout` and `--outfeed_count` override the
file. The offline check covers every spot's three frames (reach, joint margins,
clearance from the printer, camera height): both layouts pass for the defaults.
Geometry: `src/core/outfeed.py`. The committed `scene.updates.pbtxt` keeps spot 0
of the line, so a deploy without `configure_cell` still has one spot.

**Steps**, each ending in a demo:

1. **One fixed spot, no A.** Pick from the bed, release at spot 0, back to `view`.
   Demo: one cycle ends with the part at spot 0. **DONE 2026-11-24.**
   * `outfeed` section in `configs/rebot/app_config.yaml` (`OutfeedConfig`, a list
     of spots, each with a place, pre-place and approach frame; only the first is
     used). When set, `build_machine_tending_behavior_tree` builds
     pick, `build_release_to_outfeed_subtree`: the machine load subtree on the
     spot's frames (no new motion code), then a move back to `view`. A cell without
     the section builds the machine tending cycle as before.
   * Spot 0's frames (`outfeed_0_place`, `_preplace`, `_approach`) are in
     `configs/rebot/scene.updates.pbtxt`, from `src/core/drop_off.py` at x = -0.10
     (x = 0.30 since the order was reversed), y = -0.50, 75° tilt, tool yaw -90° (`yaw_degrees`; the lean no longer follows
     the spot's bearing, so every spot has the same orientation). They are belief-world frames: `apply_scene_updates` with
     the three blocks is enough, no Gazebo reset.
   * On k3s, one Benchy cycle (`configure_cell --apply --target test_benchy`, then
     `omts_app`, 53 s) ended with the part on the ground at x -108.7, y -504.0,
     z 25.4 mm, flat (the same height as at A): 8.7 mm and 4.0 mm from the spot's
     centre, which is the grasp offset. Its yaw was -101°, turned with the spot's
     bearing; with the yaw fixed at -90° (second run) it ended at x -106.5,
     y -505.6, yaw -90.4°: axis aligned. Not recorded: the release itself (the pose logger lost the stream
     when the simulation restarted), so release drift at the spot is unchecked.
   * With the layout in config (see above), on k3s after a redeploy: `configure_cell
     --apply --target test_benchy --outfeed_layout line` then one cycle ended at
     x -102.0, y -505.5, yaw -90.1° (spot 0 at -100, -500); with `arc` it ended at
     x -85.6, y -498.2, yaw -99.9° (spot 0 at -86.8, -492.4, bearing -100°).
   * The existing test of the A-and-return cycle now builds its tree with
     `outfeed=None`, since the committed cell no longer runs it; a new test checks
     the outfeed cycle's shape and that nothing sets the part down at A.
   * Names in the tree and logs still say "Load Vise", because the load subtree is
     reused; rename if it gets confusing.
2. **A spot per cycle.** The spot is chosen by the operation, which the host
   starts once per part. Demo: three parts end in a row, and the gripper clears
   the neighbour. **DONE 2026-11-24.**
   * `omts_app --outfeed_spot=K` (and `build_machine_tending_behavior_tree(...,
     outfeed_spot=K)`) builds the cycle for spot K of the config's line; a spot
     outside it is refused. The tree stays one cycle per operation, so no counter
     is needed in it: choosing the frames at run time would need dynamic frame
     names, and the host has to put the next part on the bed between operations
     anyway (step 3), so the host passes the index.
   * `configure_cell --keep_parked` puts the target on the bed and leaves the other
     parts where they are, so parts already in the line stay. Without it the tool
     parks every other part, which clears the line.
   * The loop, from the repository root (three parts, line layout):
     ```bash
     k=0
     for P in rebot_printed_part test_cuboid_40x40x40 test_benchy; do
       bazel run //research/tools:configure_cell -- --out /tmp/cell_$k --apply \
         --keep_parked --target $P
       bazel run //src:omts_app -- --address=localhost:17080 \
         --config=/tmp/cell_$k/app_config.yaml --num_cycles=1 --outfeed_spot=$k
       k=$((k+1))
     done
     ```
     Reset first with `configure_cell --apply` (no `--keep_parked`), which parks
     everything. Each new part is registered by its first cycle (about a minute).
   * On k3s, three cycles (default part, 40×40×40 cube, Benchy), each "Execution
     successful" in 45 to 110 s, left the parts at x -100.1, -0.1 and 103.6 mm
     (spots at -100, 0, 100) and y -505.8, -505.8, -505.5 mm (spots at -500), all
     flat. The cube's yaw read -279.1° against -90.0° and -89.9° for the other two;
     that reading is not reliable (see the arc run below: the yaw formula used
     breaks for a part that is upside down, and the cuboids can be). The earlier
     parts did not move when
     the next was released beside them, so the gripper clears a neighbour 10 cm
     away. Not measured: the release itself (the pose logger still loses the
     stream after a simulation reset).
   * **Parts must be at least 25 mm tall** (section 4a): a 20 or 22 mm cuboid
     failed, the gripper body reaching the ground at the spot, as it does at A. A
     first attempt with them as parts 2 and 3 failed at the first of them
     (the retract after the pick) and left it held by the gripper, which then
     failed the next cycle's pick: reset with `configure_cell --apply`.
   * **Five spots, arc layout** (2026-11-24), parked parts only: the default part,
     the 40×40×40 cube, the Benchy, the 80×20×40 cuboid and the lying 30×60
     cylinder, one operation each, each "Execution successful" in about 70 s
     (registration included). They left the parts at a radius of 505.7 to 505.9 mm
     and bearings -100.0°, -88.0°, -76.0°, -64.0° and -51.9° (spots at 500 mm and
     -100° + 12° k): 5.7 to 5.9 mm from their spots' centres, a constant grasp
     offset, all at their resting height (z 15.0, 20.0, 25.4, 20.0 and 15.3 mm).
     Yaw, read as Euler angles: the default part and the Benchy equal the bearing;
     the cube (92.0°) and the 80×20×40 (116.0°) equal the bearing + 180° with a
     roll of 180°, that is, they are upside down, which a cuboid cannot show and
     which the estimator does not tell apart. So every part is aligned with its
     bearing. (An earlier reading of "9° off" for the cube and "35° off" for the
     80×20×40 used 2·atan2(qz, qw) as the yaw, which is wrong for a part with a
     roll of 180°; it was a mistake in the check, not in the placement.) The
     95×20×40 cuboid, tried first at spot 4, failed twice at "Estimate 6D Workpiece
     Poses": the estimator returns 0 pose estimates for it on the bed. Parts under
     25 mm are out (the 20 and 22 mm cuboids). The standing cylinder failed at the
     pre-grasp (the planner finds no path: 2 pose estimates, then "Move to Dynamic
     Pre-Grasp" fails), as in step 4b: its grasp direction is arbitrary, so it needs
     the lean-toward-the-robot rule. The lying cylinder worked. Copies of the
     default part, which would give five identical parts, were tried and dropped:
     they need new scene objects in the deployment.
   * **Check each step.** An earlier arc attempt ran straight on after a cycle that
     never started ("Solution not ready" right after a reset), so the default part
     stayed on the bed and the next targets were put on top of it; the next pick
     failed. The loop must stop at the first failure, and the first target after a
     reset is the part already on the bed.
3. **Supply the parts.** One command that loops over the parts. Demo: five cycles
   leave five parts in the line. **DONE 2026-11-24.**
   * `research/tools:fill_outfeed`: for each part, in order, `configure_cell
     --apply --keep_parked --target <part>` (the next part on the bed, the spots'
     frames, the simulation brought to the world), then `omts_app`'s cycle for that
     spot, in the same process. It stops at the first failure and prints how to go on
     (`--first_spot K --parts ...`); `--reset` first parks every part. It refuses a
     part under 25 mm, an unknown or repeated one, and more parts than spots.
     Defaults: the five that worked, in this order: the default part, the 40×40×40
     cube, the Benchy, the 80×20×40 cuboid and the lying cylinder.
     `configure_cell.main` takes an `argv` for it. Tested with the two calls
     mocked (`test_fill_outfeed`).
   * On k3s, `fill_outfeed --reset --outfeed_layout arc` filled the arc: spot 0
     ran; the command stopped at spot 1 with "Solution not ready", the
     `code-execution` container having been OOM-killed (3 restarts that run); resumed
     with `--first_spot 1`, spots 1 to 3 ran and it stopped again at spot 4 with the
     same error, the restart count unchanged; `--first_spot 4` then finished. The
     five parts ended at a radius of 505.6 to 505.9 mm, bearings -100.0° to -51.8°,
     5.6 to 5.9 mm from their spots' centres, at their resting heights. The stop
     and resume worked as designed; the readiness error is the cluster's (the
     container's memory limit is not ours to change), and a retry for it is not
     built.
   * **The held part hit the printer on the way to the nearest spot** (2026-11-25,
     reported on the line's spot 0 at x = 0.30). Cause: the release step is the
     machine load subtree, which, when the cell has an enclosure
     (`robot.enclosure_object_name: "printer"`), excludes printer↔part and
     gripper↔printer from the planner's collision checks on every move, so the
     arm can reach into a machine. The planner was told to ignore the printer.
     The release now builds that subtree without the enclosure (the outfeed is
     outside the printer, next to it). Measured: the held part's pose logged in
     Gazebo through the transit to spot 0, against the printer's collision boxes:
     -1.0 cm (1 cm inside the front-left bezel) without the fix, +0.6 cm (clear of
     the left wall) with it; both runs finished "Execution successful". The
     grasped part is attached to the arm's flange before the move, so the planner
     does check it (the code excludes part↔ground on purpose, which only makes
     sense if it does), except against the printer where it was excluded.
     The margin is thin: an offline joint-space sweep of the view-to-spot move put
     the nearest spots within 1 cm of that bezel and the farther ones at 2.7 to
     4.4 cm. A transit waypoint out to the robot's right (offline search: about
     (0.05, -0.35, 0.20), tool at the spots' orientation, 3.1 cm worst over both
     layouts) would add margin.
   * **A transit waypoint** (2026-11-25), as asked: the `view` pose turned -90°
     about the robot's base, so the tool faces the outfeed (a pure swing of joint
     1 from the `view` configuration). `outfeed_transit` is a frame that
     `configure_cell`'s outfeed group creates and keeps as `view` turned by
     `transit_rotation_degrees` (cell_params.yaml, -90; the skill's
     `Outfeed.transit_rotation_degrees`), following `view` when the printer or camera
     moves; the committed scene has a copy. The cycle goes `view -> transit ->
     spot approach -> pre-place` and returns `transit -> view` (`OutfeedConfig.
     transit_frame`; without it the moves are as before). Offline, a path check
     (joint-space interpolation, so approximate) over both layouts' five spots
     gives at least 3.1 cm from the printer (line spot 0, link4 to the left
     wall), 9.5 cm for the swing from `view`, and 8.7 cm or more for every other spot;
     `check_cell` runs it, so the checks take about 36 s instead of 22 s (once per
     fill). Measured in Gazebo through the transit to spot 0, the held part's
     closest approach to the printer: -1.0 cm originally, +0.6 cm with only the
     planner fix, 6.3 cm with the waypoint (the closest point is now as it lifts out
     of the printer, not at the corner). Both layouts then filled all five spots
     with the checks on, 46 to 68 s per cycle (about 6 s more than before: the
     detour). The arc's parts ended 5.6 to 5.9 mm from their spots; the line's
     poses were not read after this run.
   * **Checks once per fill** (2026-11-24). `configure_cell`'s offline checks take
     about 22 s (measured: 21.7 and 21.6 s, file mode, no cluster) and ran before
     every part, while the arm waited. `fill_outfeed` now runs them once before the
     first part, for each distinct part height (the default part and the lying
     cylinder share 15 mm: three runs for the five default parts), and passes
     `configure_cell --skip_checks` for every part. A failed check stops it before
     anything is applied (`--force` goes on; `--skip_checks` runs none). On k3s,
     five spots in the arc: 2.9 to 3.3 s to put each part on the bed (the cluster
     calls: the skill and the simulation sync), against about 25 s before, and 41
     to 64 s for each cycle (the 64 s one includes registering the cylinder). The
     parts ended 5.7 to 5.9 mm from their spots, as before.

**Open:**

* Where the counter lives: the host passes the index to each operation in step 3;
  before that it could live on the blackboard.
* Five parts in the sim are five separate objects, and the pose estimator tracks one
  scene object. Whether it finds any of five identical parts is not checked; check
  it before step 3.
* The parked parts' height is the same as A's (`a_frames` takes the part's half
  height), so a taller target needs its spots moved, as A's frames are today.

## 5f. Milestone 4: The arm finds the printer and opens its door (2026-11-19)

Goal: a reBot-class arm finds the printer from an ArUco marker on its door,
finds the door handle, opens the door as far as it can, then hands over to the
existing unload cycle. Closing the door is out of scope. Plan and decisions
(D1-D33) live in a private planning folder; the ones that bind this section:

* The printer: the project is tested with the Prusa Core One+ (Gen 2). The
  simulation model is built from the original Core One meshes, so every door
  number here is a simulation number; real-printer behavior is UNVERIFIED.
* The door plane must be at least 0.47 m from the robot's base axis: printer
  distance d >= 0.675 m (at the cell's committed 0.5895 the door hits the arm,
  5f.2). The door test uses its own layout at d = 0.80 (5f.7).
* theta is the door angle: 0 closed, 180 deg fully open. The SDF joint is
  q = pi - theta (closed = 3.14159, the joint's upper limit; open = 0),
  isolated in `src/core/door.py`.
* Handover to the unload cycle only on a marker-measured theta lower bound
  >= 90 deg; commanded or joint theta never passes.
* No `<static>` (it would freeze the hinge), no `.mtl`.
* Simulation only until the real-arm steps, which need explicit consent.

**Status (2026-12-01, simulation only, real-printer behavior UNVERIFIED):** the
door behavior is one behavior tree of installed skills (5f.9), run by
`tools/printer/demo_open_door.sh`. The arm looks at one ArUco marker (id 1,
74 mm, on the door handle's marker plate since 2026-12-10; it was on the
glass, 80 mm) from its look pose, or from up to three fallback look poses
when the marker is not located (5f.5, re-tuned in 5f.13), writes the measured
printer pose, grips the turning bar of the design G handle (5f.13; it
replaced the D handle on 2026-12-08) 0.10 m beyond the door's free edge, and pulls the door to 130 deg
in one blended JOINT motion (Gazebo 129.44 deg), with the printer at d = 0.80
anchored to `rebot_ground`. The arm only ever pulls the bar (5f.13). Handover to the unload cycle is not wired in. Open items and
the next steps: 5f.10; what a real camera still needs: 5f.11; the printer
setup tool and the marker label: 5f.12. 5f.1-5f.6 are history: what they say about markers 2 and
3, 50 mm tiles, the wrap grasp, the stepwise arc or printer drift is superseded;
what 5f.4-5f.12 say about the marker on the glass (its pose, 80 mm, the look
poses' incidences) is superseded by 5f.13 (the marker on the handle's plate).

Section numbers changed on 2026-12-01 (old -> new): 5f.1-5f.3 unchanged,
5f.5-5f.6 -> 5f.4, 5f.7 -> 5f.5, 5f.8-5f.10 -> 5f.6, 5f.11 -> 5f.7,
5f.12 -> 5f.8, 5f.13 -> 5f.9; 5f.10 is new (open items). There never was a
5f.4 or a 5f.14-5f.18; the real-arm steps they stood for are in 5f.10.

### 5f.1: the door line is in this branch (done)

* `origin/rebot-prusa-integration` merged into `feat/printer-door` (`origin/main`
  did not contain the door line, f88943e, so "merge main" did nothing).
  Two BUILD conflicts, kept both sides. `bazel build --nobuild //...` and
  `bazel test //tests/...` passed.
* `DOOR_CLOSED_ANGLE` and the closed-door pbtxt use 3.14159, the SDF's joint
  upper limit (it was 3.141596, above it).

### 5f.2: the angle oracle, and where the printer must stand (done in Gazebo; history)

* `research/tools/door_angle.py` reads the recorded Gazebo pose topic and prints
  theta from `door_link`'s yaw and how far the printer base moved
  (`bazel run //research/tools:door_angle -- /tmp/poses.jsonl`; recording:
  `tools/printer/README.md`, "Step by step").
* Oracle check: setting the joint to q = 3.14159, 2.36, 1.571, 0 gave
  theta = 0, 44.8, 90, 180 (within 0.1 deg after settling).
* **Finding:** at the cell's committed distance (0.5895) the door hits the arm
  from theta ~ 50 deg and pushes the printer base 5 mm. This is why the door
  needs d >= 0.675.
* **Finding:** `fixed_in_root` cannot be set from the SDF here: a `<joint>` with
  parent `world` is rejected by `sdf_to_scene_object` ("Cannot convert SDF joint
  with parent name 'world'"). Anchoring by reparenting the printer to
  `rebot_ground` does work (5f.7).

### 5f.3: theta is one belief state; door frames follow it (done)

* `src/core/door.py` (math only): theta <-> q, the hinge in the printer frame,
  the marker pose in the door frame, the D handle's geometry, any door-frame
  pose in the printer frame at theta. `test_door_model` checks the SDF frames
  against it.
* `3d_printer.sdf` has the frames `door_hinge_axis` (on `base_link`),
  `aruco_1` and `handle_grip` (the bar's centre; both on `door_link`).
* The belief door and its frames follow the joint: frames were checked at
  theta = 0, 45, 90 against the model (0.00 mm). `tools/printer:control_door`
  sets or reads the joint.

### 5f.4: the marker renders in Gazebo and is found by `aruco_pose` (done)

* `skills/perception/aruco_pose.py` (numpy + OpenCV only): DICT_4X4_50 corners,
  IPPE pose with the two-solution error ratio, one viewing rule (incidence,
  side px, reprojection, ratio), and a synthetic renderer for tests.
* `models/printer_markers/make_markers.py` writes `models/printer/doorHandle/aruco_1.glb`
  (a quad with an embedded PNG; the SDF material ignores texture maps).
* **Embedded-texture GLBs render in Gazebo:** the wrist camera's image of the
  tiles was decoded with reprojection 0.01 px (measured with the earlier 50 mm
  tiles). Frames come from the Gazebo topic `/orbbec_camera/rgb`.
* **Finding:** the pane is translucent, so the printer interior shows through
  it behind the marker; the white quiet zone renders grey but detection is
  unaffected.
* **Finding:** a host tool cannot capture the camera: the resource handle's
  address is the in-cluster `istio-ingressgateway...svc.cluster.local`, which
  does not resolve on the host. Capture belongs in a skill (5f.5).
* **Finding:** `tools/jogging/move_to_joint` cannot take explicit joints on this
  stack (`Cannot convert [...] to JointVec`); the door tree moves to its look
  pose with `move_robot` and a `JointVec` instead.

### 5f.5: the printer is found by its marker and the belief follows (done, simulation)

* Skill `ai.omts.detect_aruco_markers` (`skills/perception/`, target
  `//skills/perception:detect_aruco_markers_skill`, stateless, never writes the
  world): captures only the configured RGB sensor of the camera given in its
  `camera` parameter (a `ResolvedDependency`, so the manifest declares no
  dependency and needs no allowlist entry), finds DICT_4X4_50 markers
  (sub-pixel corners), applies the viewing rule (defaults: incidence 10-60
  deg, side >= 50 px, reprojection <= 1 px, IPPE ratio >= 3), and returns the
  marker's `root_t_marker`; with its `printer_t_marker` it also returns
  `root_t_printer`, upright (roll and pitch zero) and computed yaw first, so a
  tilt of the marker does not move the printer's position. Errors: 2001 bad
  parameters (also a NaN or negative viewing-rule override, a minimum
  incidence at or above the maximum, or a sensor the camera does not have,
  checked before the capture; the message lists the sensor names); 2002
  capture failed: no or invalid intrinsics, intrinsics for another
  resolution, a principal point outside the image, an empty or non-8-bit
  image (a 16-bit colour image used to wrap around and read as 2003); 2003
  missing id (the message gives the image's brightness and saturated/black
  share); 2004 viewing rule, a marker id seen twice, or a non-finite pose.
  Registered in `rebot_solution`.
* **Measured in Gazebo (2026-12-01, d = 0.80, look pose):** marker 1 at
  incidence 15.7 deg, IPPE ratio 452, side 117 px, reprojection 0.01 px;
  printer found at (0.8025, -0.0052, 0.0002) against the true
  (0.8000, -0.0064, 0.0): 2.5, 1.2 and 0.2 mm. Offline, yaw first moved the
  test image's printer error from 7.2 to 2.0 mm.
* **Accuracy at the handle (offline, look pose, 0.3 px corner noise, p95):**
  yaw first improves the printer's origin (19.5 -> 6.5 mm) but not the
  handle's grip point (10.5 -> 10.3 mm): the remaining yaw error moves the
  grip point, 0.36 m from the marker, by 6.4 mm per degree, and the open
  gripper had 7.5 mm to the printer's wall at the grasp with the D handle
  (5f.8; E rev 3's CAD check: 14.9 mm to its rail and arms, 39 mm to the
  frame, grasp zone +-10 mm sideways; 15.1 mm from the open finger to the
  rail's collision boxes offline, 5f.13).
  `test_detect_aruco_markers` (`LookPoseTest`) checks the error at the handle.
  Averaging 5 frames would gain only 0.2-0.6 mm (not implemented).
* **Look poses (step 1 of the tree, 5f.9).** `door.look_joints` is tried
  first, then `door.look_joints_fallbacks` (3 poses in
  `configs/rebot/app_config.yaml`, tuned for d = 0.80) in order. Each try is
  look move -> `detect_aruco_markers` -> `update_world`; a failed try (look
  move failed, marker not found, ambiguous or too shallow) writes nothing and
  falls to the next pose; when all fail, the tree fails before the arm
  approaches the door. Offline numbers (synthetic, not measured): the primary
  pose sees the marker at 15.7 deg incidence at the nominal printer pose, only
  5.7 deg above the 10 deg minimum; with the printer 3 cm and 3 deg off it
  drops to 9.8 deg and about 55% of noisy detections are rejected. The
  fallbacks F1/F2/F3 give 28.0/31.5/28.9 deg nominal, >= 20 deg with the
  printer +-3 cm +-3 deg, and accept 100% at 0.1-0.3 px of corner noise. At
  the default printer distance d = 0.5895 the fallbacks do not work
  (incidence above 60 deg) and the primary is marginal (marker 5 px from the
  image edge).
  **Simulator check of the fallback poses (Gazebo, 2026-12-02):** each pose as
  the only look pose found the marker and opened the door to 20 deg (exit 0):
  F1 incidence 28.0 deg, ratio 1493, side 132 px, printer found at
  (0.8016, -0.0055, 0.0004) m; F2 31.5 deg, 267, 130 px, (0.8015, -0.0053,
  0.0000); F3 29.0 deg, 73, 131 px (reprojection 0.10 px), (0.8013, -0.0053,
  -0.0003); the true printer is at (0.8000, -0.0064, 0), so the error is under
  2 mm in each. With a primary pose turned away (joint 1 + 0.6 rad) and F1 as
  the fallback, the first try ended with "marker 1 not found (saw []; image
  1280x800, mean 175, 0.0% saturated, 0.4% black)", the tree went on to F1 and
  opened the door: the fall-through works in the executive. NOT tested in the
  simulator: a printer moved by +-3 cm / 3 deg, the primary pose failing for
  the viewing rule (only for "not found"), and d != 0.80.
* A `BlackboardValue` (`<detect>.result.root_t_printer`) binds into the nested
  `a_t_b` of `update_world.UpdateTransformRequest` when built with the skill's
  wrapper classes (`skills.intrinsic.update_world.intrinsic_proto.world.*`), so
  detection and the world write run in one tree.
* **Demo (Gazebo, history: d = 0.675, three markers):** with the printer truly at
  (0.675, 0.000) and the belief at (0.5895, -0.0064), the measured pose was
  (0.6749, 0.0001), yaw error 0.04 deg, about 0.1 mm from Gazebo.
* Tests: `test_detect_aruco_markers` (synthetic image of the one marker: the
  printer pose within 4 mm and 2 deg of yaw, reprojection under 1 px; a
  missing id, a viewing-rule failure, a face-on view, a non-finite pose,
  missing intrinsics, a missing camera and bad parameters raise; no printer
  pose without `printer_t_marker`; the image and intrinsics checks, a marker
  seen twice, the sensor-only capture, and the error at the handle above).
  `test_open_door_behavior` (`LookPosesTest`) covers the look-pose Fallback.
* **Not done (plan D14, D17):** the closed-door check (discovery trusts
  theta = 0), the second-view gate and the prior write-back on failure. The
  simulation door is closed in every run.

### 5f.6: first pulls in Gazebo, the passive hinge (history, superseded by 5f.7-5f.9)

* `//models/printer:hinge=passive` adds a Gazebo `JointStatePublisher` plugin
  to the model through a genrule; core then skips its default joint position
  controller (`world_object_plugin.cc:GetGzPluginsForCollection`). A commanded
  position no longer moves the door; the arm does. After a deploy the sim needs
  `--reset_sim` to take the new model. This is still how the demo runs.
* The first pulls (a wrap grasp on a blade handle, 6 deg linear steps, printer
  free at d = 0.675) reached 29-42 deg and dragged the printer 3-8 mm. They
  taught: the jaws must close across the handle's thin side, the gripper must
  be open before the approach, the printer must be anchored, and a debug
  camera can be added to Gazebo with `gz service -s /world/default/create` and
  an SDF with a camera sensor (a sim reset removes it).

### 5f.7: anchoring and belief sync (done, simulation)

* **The door-test layout.** `--//models/printer:layout=door_test` applies
  `configs/rebot/printer_door_test.updates.pbtxt`: the printer at
  (0.80, -0.0064) in the root frame, yaw 90 deg (d = 0.80, in line with the
  arm), reparented to `rebot_ground`, so Gazebo welds its base to the ground;
  printer drift 0.0 mm in the recorded swings (a 36 deg pull, the 135 deg
  demo and the 170 deg request of 5f.9). The part moves with the bed. Earlier door
  runs used d = 0.675 (5f.5, 5f.6) and 0.775; the committed numbers below are
  all d = 0.80.
* **This is a separate layout from the cell cycle's.** 5d's printer-distance
  limits (cycle passes 0.44-0.78, use 0.44-0.76) are the unload cycle's, and
  the door needs d >= 0.675; the overlap 0.675-0.76 is untested for the door
  (the door's look poses are for 0.80), and the cycle is not tested at 0.80.
* **Note (stale frames in this layout):** the layout moves only the printer and
  the part. The cell's `view` frame and `outfeed_transit` stay at their
  d = 0.5895 poses, and `configure_cell --apply` then shifts them from that
  stale base. Do not run the unload cycle or `configure_cell` on the door-test
  layout without re-placing them.
* **Belief sync.** The hinge is passive in Gazebo, so the belief joint does not
  follow by itself. The tree writes the belief door angle after its swing
  (5f.9). For a live RViz during the swing, `tools/printer:sync_door` streams
  `door_link` and `crank_handle` poses from `/world/default/pose/info` into the
  belief joints `door_hinge` and `crank_pivot` (default 10 Hz, 0.2 deg
  threshold). It writes whenever Gazebo differs from the belief, so it also
  puts any other write (the tree's own) back to Gazebo's angle; it skips
  non-finite angles, times out a read that gets no message, and refuses a
  non-simulated deployment. It needs the `gz` CLI and `GZ_PARTITION`, `GZ_IP`,
  `GZ_RELAY`. Verified: after a pull to 118.7 deg the belief door read
  118.7 deg.

### 5f.8: the D handle beyond the free edge, and why JOINT motion (done, simulation)

* **The handle.** Two horizontal arms (purple cylinders, r 6 mm, on
  `door_link`) run from the pane's free edge to sphere corners 0.10 m beyond
  it; the straight vertical bar between the corners (link `crank_handle` on
  `crank_pivot`, light blue) turns freely and is the gripped part. The bar is a
  rectangular prism (0.040 x 0.016 x 0.100 m) whose long face points at the
  robot at the closed door (`door.HANDLE_BAR_YAW_RAD`), so the pinch fingers
  close flat across the thin side. Because the bar turns, the wrist does not
  have to: the tool points from the robot's base at the grip point (`RADIAL`).
* **Why beyond the edge:** a handle on the pane's front face is behind the pane
  once the door passes 90 deg. Beyond the free edge the pane is never between
  the robot and the bar.
* **Sizes from the gripper:** the open gripper body is +-40.7 mm tall and the
  pinch gripper always opens fully (fingers' outer faces at +-63 mm), so the
  bar is at least 0.097 m long and stands 0.10 m beyond the pane edge: at
  0.06 m the fingers hit the pane edge, at 0.08 m the open gripper's finger
  hits the printer's front corner (`gripper_right` against `printer.base_link`)
  and other tool azimuths (0, 15, 30 deg) collide or leave the grasp out of the
  wrist's limits. At 0.10 m the margins are small (offline box separation,
  level radial approach, d = 0.80): 7.5 mm from the open gripper to the
  printer's left wall at the grasp, 8.1 mm to the pane at 135 deg, 2.3 mm at
  145 deg (`HANDLE_STANDOFF_M` in `src/core/door.py`). The bar centre is at
  door height 0.175, the highest at which the top arm stays inside the door
  mesh (top 0.248). The tool goes 15 mm past the bar's axis so the bar sits on
  the fingers' flat pads. The bar's visual and collision are both 0.100 m
  long.
* **The arc skill does not turn the tool with the pivot** (no roll about the
  approach axis): the gripped part must spin freely, as this bar does on
  `crank_pivot`.
* The printer is fixed to the ground in this layout, so (read from the
  simulator source) the gripper welds nothing and holds the bar by friction.
* **Reach, and why JOINT:** the bar swings on a circle of radius 0.454 m about
  the hinge, which is 0.618 m from the robot's base (hinge at (0.595, 0.168)
  in the root frame at d = 0.80). The grip point passes within 0.164 m of the
  base axis at about 72 deg (computed with `src/core/door.py`): the gripper
  goes over the base's vertical axis. The arm can do that (an offline IK that
  tracks the joint branch reaches 114 deg), but the planner's **LINEAR**
  Cartesian segments cannot: with them the swing stopped at 48-63 deg however
  the arc was cut (55 deg at d 0.775, 60 at 0.80, 63 at 0.81; no grasp from
  d 0.815). With JOINT motion (each waypoint a joint-space goal; `ANY` the
  same) the door opens to about 115 deg (requested 115, executed 114: the
  arc snaps to its 3 deg waypoints), to 135 deg, and (in an earlier run that
  executed as far as it could) to about 145 deg when asked for 180: the far end
  is the arm's reach. The current tree preplans each swing, so a target it
  cannot reach falls back to a shorter swing instead (5f.9). Moving the printer 0.2 m to the
  robot's left also reached 115 deg with LINEAR, but the printer stays in line
  with the arm. Swing time: see 5f.9.

### 5f.9: the door behavior from skills (done, simulation; current)

The whole behavior is one behavior tree built only from installed skills, so it
can be rebuilt in a real Intrinsic solution without custom scripts. The only
other node is the pinch gripper adapter's short PythonScript dwell after each
gripper command.

| Step | Skill | What it does |
| --- | --- | --- |
| Open the gripper | `ai.intrinsic.control_pinch_gripper` | First, before any move, so a handle held after an earlier failed run is let go. |
| Look and locate the printer | `ai.intrinsic.move_robot`, `ai.omts.detect_aruco_markers`, `ai.intrinsic.update_world` | A Fallback over the look poses (`door.look_joints`, then `door.look_joints_fallbacks`; 5f.5). Each try: joint move to the pose (fully collision checked), measure `root_t_printer` from marker 1, write it as the printer's pose through the blackboard. A failed try writes nothing and falls to the next pose; all failing fails the tree before the arm approaches. With `door.detect` false: only the move to `door.look_joints`. |
| Arc frames | `ai.omts.generate_arc_frames` | Reads the pivot (`printer:door_hinge_axis`), the grip point (`printer:handle_grip`) and the radial origin (`root`) from the world and writes `door_arc_pregrasp`, `_grasp`, `_wp_00..` and `_retreat` as root-frame frames. Locks the universe; needs no equipment; never moves a robot. Rejects steps above 10 deg (2101), \|total\| above 360 deg, a RADIAL azimuth change above 45 deg between neighbouring frames (2105; the bound is per step, so more waypoints let the same geometry pass: d 0.70 with 14 waypoints fails at 52 deg although `DoorConfig` accepts it), negative grip depth or approach offset, non-finite inputs, and input frames named `<prefix>_*`. Frames of another prefix, and waypoints beyond the current count, are never removed. |
| Grasp | `ai.intrinsic.move_robot`, `ai.intrinsic.control_pinch_gripper` | Pre-grasp (ANY, fully checked), grasp (LINEAR), close. |
| Swing | `ai.intrinsic.preplan_motion`, `ai.intrinsic.move_robot`, `ai.intrinsic.update_world` | A chain of Branches, longest swing first. Each Branch's condition is a `preplan_motion` of exactly that swing's blended JOINT `move_robot` parameters (it moves nothing). The preplan is a close proxy, not an exact test: it plans in a copy of the belief world from the belief joints, while `move_robot` plans from ICON's last commanded position, and any preplan error (an unreachable planner, say) reads as "cannot be planned". If it passes, the swing runs, then a best-effort write of the belief `door_hinge` to the angle reached; if `move_robot` then fails (its own plan or while executing), the tree releases the handle, backs off and fails (no shorter swing from mid-arc). If it does not pass, the next shorter swing is considered; the last else releases, backs off and fails. Either way the end state is the gripper open and the arm backed off. |
| Release, retreat | `ai.intrinsic.control_pinch_gripper`, `ai.intrinsic.move_robot` | Open, then back off 6 cm along the tool's -Z. |

Only the grasp, the swings and the back-offs exclude gripper vs
`printer/crank_handle` from collision checking; the look and the pre-grasp
keep full checking. The handle entity's name is checked against the world when
the tree is built (a misspelled entity would exclude nothing).
`ai.intrinsic.preplan_motion` is installed with `rebot_solution`. A Fallback
over the swings (the earlier design) also moved to a shorter swing after a
failure in mid-motion, starting it again at the first waypoint with the handle
held.

* Code: the tree is `src/behaviors/open_door.py` (`build_open_door_tree`); the
  skill is `skills/motion/` (proto `omts.motion`, math in `arc_math.py`, which
  matches the retired scripted tool's maths, kept as the reference in
  `tests/unit/test_arc_frames_math.py`); `tools/printer:open_door_bt` builds,
  dumps or runs the tree; `tools/printer/demo_open_door.sh [target_deg]`
  deploys, resets Gazebo and runs it (steps and flags:
  `tools/printer/README.md`).
* **Committed numbers** (`door:` section of `configs/rebot/app_config.yaml`,
  `AppConfig.door`, `None` for the other cells; since 5f.13): target 130 deg,
  52 waypoints (2.5 deg apart; `DoorConfig` rejects steps above 10 deg, as the
  skill does), fallbacks 115, 90 and 60 deg; grip depth
  0.015 m, approach offset 0.06 m, `RADIAL` orientation, pitch 0, joint
  tightness 0.05 rad; marker id 1, 74 mm, on the handle's plate; frame prefix `door_arc`; one look
  pose plus 3 fallback look poses (for d = 0.80 only, 5f.5). Printer at
  d = 0.80 (5f.7); build flags `--//models/printer:door=closed
  --//models/printer:hinge=passive --//models/printer:layout=door_test`.
* **Runner:** `open_door_bt` refuses (exit 4) unless the door is known closed
  (in simulation: belief and Gazebo within `--closed_tol_deg`, default 2, at
  most 5); on a non-simulated deployment only with both `--allow_real` and
  `--door_is_closed`, since a real door has no angle sensor (PrusaLink and
  Prusa Connect expose no door state) and the operator must make sure it is
  closed; it then writes the belief door joint closed before the run (a
  belief-world write, nothing moves). After the run it prints the door angle
  against the target and says where the exit code comes from: in simulation
  Gazebo's measured angle when readable, else the belief; on a real cell the
  belief, which is the commanded angle, not a measurement. Exit codes: 0
  reached (within `--reach_tol_deg`, default 2, at most 20;
  `--tolerance_deg` is a deprecated alias), 1 tree failed, 2 bad arguments,
  3 stopped below the target minus `--reach_tol_deg`, 4 refused, 6 setup
  failed before anything moved (config or missing `door` section, connection,
  tree build, missing printer or door joint). `control_door` defaults to
  `status`, refuses writes when not simulated, and `--action=set` needs
  exactly one of `--angle` and `--theta_deg`. Recovery after a cancelled
  run (none of the tree's release or back-off steps run): the module
  docstring of `src/behaviors/open_door.py`, "After a cancelled run".
* **Simulator re-run with the 2026-12-02 code** (look-pose fallbacks, runner
  exit codes, the aruco skill with the sensor-only capture and the intrinsics
  checks): default target 135 deg: Gazebo door 134.35 deg, belief 134.3 deg,
  `Result from Gazebo (measured)`, printer base moved 0.0 mm, exit 0; the door
  went from 3 to 133 deg in 9.7 s and the recording lasted 36.9 s (simulation
  time); detection from the primary pose: incidence 15.7 deg, ratio 452,
  side 117 px, printer at (0.8025, -0.0052, 0.0002) m. The fallback poses:
  see 5f.5.
* **Verified in simulation** (`demo_open_door.sh`, 2026-12-01, the code of
  that day: one look pose, exit code from the belief; all times are
  simulation time): default target 135 deg: Gazebo door 134.35 deg,
  belief 134.3 deg, printer base moved 0.0 mm, exit 0. The door went from 3 to
  133 deg in 9.7 s; the recording, from its first sample to the end, is
  37.4 s. The pre-grasp with full collision checking planned. Target 170 deg
  (beyond the arm's reach): the first preplan failed and the tree fell back to
  a shorter swing in one move: door 112.9 deg in Gazebo and belief, exit 3
  (stopped below the target), drift 0.0 mm. The pre-run Gazebo read
  (`gz topic -n 1`) worked.
* **Not verified:** a swing that fails while executing (release, back off,
  fail) is covered by unit tests only, not run in simulation; anything on a
  real printer or arm.
* **Known gaps:** the belief `crank_pivot` is not updated after the swing (the
  bar has turned about as far as the door; harmless inside the tree because
  gripper-bar contact is excluded, but planning after the tree sees it stale);
  each gripper command is followed by the adapter's 1.5 s dwell.

### 5f.10: open items and next steps

* **UNRESOLVED: the open pane passes through the printer's right wall.** The
  hinge allows 0-180 deg, but from 136.3 deg (q 0.762; the first overlap of
  the SDF's collision boxes, offline at 0.01 deg steps) the door pane passes
  into the printer's right wall;
  the default `door=open` (q = 0, theta 180) puts the pane about 10 mm inside
  the wall. The demo stops at 135 deg, below it. Correcting it (hinge limit or
  geometry against the real Core One+ Gen 2 door) will take some effort; not
  started.
* Handover to the unload cycle: the marker-measured theta gate (>= 90 deg) and
  the closed-door check before discovery (5f.5) are not built. With the
  marker on the handle's plate (5f.13) the gate cannot use it: beyond about
  60-70 deg it is seen too obliquely and at 130 deg it faces sideways; it
  needs another source (the arc, a second marker).
* **The fallback swings leave the door in the outfeed path.** At 60 and
  90 deg the handle and pane stand in the outfeed transit path of PR #12
  (computed clearance at d = 0.5895: -0.4 cm at 90 deg, -2.1 cm at 60 deg;
  -1.6 cm at 60 deg at d = 0.80; at 113, 135 and 180 deg and closed it is
  >= 4.2 cm), and PR #12's offline checks (`printer_boxes` in
  `research/tools/cell.py`) model no door or handle. The unload/outfeed
  cycle must not start with the door left at 60 or 90 deg.
* Look poses: the 3 fallbacks are tuned for d = 0.80 and do not work at the
  default d = 0.5895 (5f.5); another printer distance needs its own poses.
* Reaching 180 deg: the arm's reach ends near 145 deg with JOINT motion. A push
  from the other side was the idea for the rest; design E's pull-only rule
  (5f.13) rules out pushing on the handle, so it would have to push the pane
  itself, and the door must also pass the item above. E's own clearance
  stops at 130 deg.
* The door-test layout's stale `view` and `outfeed_transit` frames (5f.7), and
  the untested 0.675-0.76 overlap with the cell's range.
* Re-run the `omts` cell (`omts_solution` + `omts_app`): the shared printer SDF
  changed (frames, marker, handle) and the cell was not re-run on this branch.
  The new `base_link` inertia (a uniform 25 kg box, centre of mass at the
  body's centre) is not re-verified in the simulator for the `omts` cell or
  the reBot cell's default (unanchored) layout; the door-test layout is
  anchored.
* A swing that fails while executing (release, back off, fail) is tested only
  in unit tests, never in simulation.
* The multi-marker code paths in `aruco_pose.py` and `aruco_skills.py` remain
  untested and unused: the printer carries one marker.
* Real-arm steps: on the Prusa Core One+ (Gen 2) with the real arm, only with
  explicit consent; the door's dimensions, the handle and the marker must first
  be checked against the real printer, and the camera items of 5f.11 closed.

### 5f.11: real camera readiness (audit, 2026-12-02; nothing run on hardware)

**Verdict: the detection code is ready with caveats; the chain is NOT ready
for a real grasp.** The code now fails with a code instead of a wrong pose on
the image and intrinsics problems a real driver can produce (5f.5, errors).
What Intrinsic's ROS camera service does (per the audit; not run here):
it accepts mono8, rgb8 and rgba8 (bgr8 fails, giving 2002 here), and
undistorts by default with the same K; the channel order does not matter
here (grey is the mean of the channels).

The blockers are outside the code. Each is worth 2-6 mm at the handle, where
the open gripper had 7.5 mm of side clearance with the D handle (5f.8; with
E rev 3, 14.9 mm to the handle in its CAD check and a +-10 mm sideways grasp
zone, 5f.13):

| # | Item | Status | Why it matters |
| --- | --- | --- | --- |
| 1 | Hand-eye calibration | Not done | The mount in `configs/rebot/orbbec_gemini.updates.pbtxt` is our own choice, not calibrated: 0.5 deg = 4.0 mm at the handle. Run the calibration (step 3d); `tools/calibration` is UR-specific by default. |
| 2 | Marker on the real handle | Not measured | Since 5f.13 the marker is on the handle's plate, 0.18 m from the bar (it was on the glass, 0.36 m away: 1 deg of yaw = 5.9 mm at the handle). Its pose follows the printed gizmo and the hand-placed label (`models/printer/doorHandle/README.md`); a one-time calibration per printer is recommended (5f.13). Print it matte at the exact size (74 mm). |
| 3 | Door and handle | Unchecked | The simulated handle is design G (5f.13), never printed or fitted; the real door and handle are not checked. |
| 4 | Camera device config | Missing | The reBot cell reuses `configs/omts/gemini_device_config.textproto`: the upstream lab's camera serial (`device_id` `CPEB4630008M`) and a fixed exposure of 0.002 s. It needs its own config, with exposure and gain chosen on the real cell; glare on the marker fails every detection (0/120, code 2003). |
| 5 | Driver facts | Unverified | The colour sensor's name (sim: `rgb`; read `camera.sensor_names`); whether `distortion_params` are non-zero (if D = 0 and nothing undistorts, handle p95 6.9 mm against 3.1); frame staleness and latency (settle the arm before capturing). |

Synthetic image conditions (look pose, p95 error at the handle's grip point,
mm): ideal 2.5, sensor noise 3.1, defocus r4 6.7, motion blur 7 px 4.3, JPEG
q60 3.1, dark 4.1, low contrast 4.0, over-exposed x2.5 8.6, distortion not
removed 6.9, glare: marker not found. The real-render detection in Gazebo
(5f.5: incidence 15.7 deg, ratio 452, printer within 2.5 mm) is the only
non-synthetic image so far.


### 5f.12: registered printers, one service instance each, and the watch loop (2026-12-03; simulation + mock printers only)

**Flow.** (1) `bazel run //tools/printer:setup_printer` asks for a printer's
address and PrusaLink login (password not echoed), checks it against the
printer, saves a profile (`~/.config/omts/printers/<name>.json`, mode 0600),
gives it a door marker id nobody else has (the lowest free one; a duplicate is
refused) and writes the marker as a print-ready PDF (exact size, 100 mm scale
bar; 74 mm by default since 5f.13, the label goes on the handle's marker
plate, which is its cutting and alignment template). `list`, `remove` and `measure` manage the folder. (2) `bazel run
//:rebot_solution -c opt [--repo_env=OMTS_PRINTERS_DIR=<folder>]` reads the
folder **when it is built** (`bazel/printer_profiles.bzl`, a repository rule)
and adds one PrusaLink service instance per profile, `printer_<name>`, each with
its own config; with no profiles the single default `prusalink` instance (the
`--//:printer_*` flags, or the mock) stays. The folder is copied into the
solution: setup is done once and every deploy re-reads it. A profile that cannot
be used never breaks an unrelated build: it is left out and the instance configs
fail at analysis with its file name. (3) `bazel run
//tools/printer:watch_printers_bt` runs the loop.

**The loop** (`src/behaviors/printer_watch.py`): for each printer, one
`ai.omts.read_printer_status` call bound to that printer's instance (the skill
knows one printer; the loop holds the list). `connected` is explicit: a printer
that does not answer, refuses the login or errors gives `connected = false`
with decision `PRINTER_UNREACHABLE` and the skill still succeeds; only a service
that is itself down, or a bad observation, fails it. If a printer is connected,
finished, cool and its job is not the one already handled (and, when the
printer service has an unload bed height, after `ai.omts.lower_printer_bed` has
lowered a finished print's bed, in an earlier pass: PRINTER_SERVICE_HANDOFF.md
4.3), the tree looks for
**that printer's own marker id** (so a marker that is not found means the arm is
not in front of that printer) and opens the door, then remembers the job id on
the blackboard. A failed unload remembers it too and is not retried (the
operator looks). Then a pause, and again, until the operation is stopped
(`--cycles` bounds it). The marker's pose in the printer frame is the one
configured for the door's first marker, reused for every printer: each
printer's handle carries its marker on the same plate (5f.13); swapping
gizmos between printers swaps their ids, so label the gizmo too. `--report` prints what each printer's
nodes did; `--stop` cancels a running watch (only this tool's, by tree name);
Ctrl-C and SIGTERM cancel too. Killing the client any other way leaves the
operation running in the executive.

**Simulation run** (3 printers registered, 2 mock printers, Gazebo GUI):
`a-other` (marker 2, ready), `b-main` (marker 1, ready), `c-down` (marker 3,
nothing listening). Detection log of the whole run: four `marker 2 not found
(saw [1])` (the four look poses for `a-other`: skipped, door shut), then one
`marker 1 ... accepted` (`b-main`): door 134.4 deg. Nothing repeated in the
minutes that followed (the handled-job memory); `c-down` was read each pass,
`connected = false`, skipped. Idle printers: no motion, door stayed 0 deg;
SIGTERM stopped it and printed the report.

**Not done / not verified.** Only the door is wired in: taking the part out,
the outfeed and closing the door are later (until then the door must be closed
by hand before the next unload; the tool refuses to start with the door open).
The loop reads with `read_printer_status` (and moves only the bed, with
`lower_printer_bed`): `wait_for_printer_ready` needs the
job id it waits for and blocks on one printer. Nothing checks that grasps were
computed from the job model (`read_job_model` exists; the gate is today
`ready_for_unload`). `Data` nodes with `cel_expression` are deprecated by the
SBL (they are the only way to keep the handled-job memory across passes). The
cluster has no secret store: the passwords are in the solution's config, as the
old flag did. Every printer's marker must sit where the first one is
configured (on its handle's plate, 5f.13). A printer the arm cannot reach costs one look sequence per pass
until its job is handled. No real printer was tried (login, default user
`maker`, port 80, `https`), and no printed label.

**Setup tool details.** Label: ArUco `DICT_4X4_50`, default 74 mm since 5f.13
(the handle's 100 mm plate holds its 99.2 mm label; 20-90 mm allowed, which
caps the marker's side: a bigger one does not fit the page with its
instructions on Letter, and above 74.6 mm the tool notes that the label does
not fit the plate), rasterized at 300 dpi and read by the repo's detector (id
1, side 79.93 mm, scale bar 99.99 mm, checked at 80 mm). `measure` (or
"finish now" at the end of setup) records the printed side, now only a
calipers check (74.0 +- 0.3 mm: the plate fixes the size); for a real printer
it belongs in that cell's `door.marker_size_m` (the simulation config stays
0.074: `test_open_door_behavior` checks it), and nothing reads the profile
for it yet.

### 5f.13: the design G handle and the marker on its plate (2026-12-10; simulation only)

The simulated D handle (purple arms, sphere corners, mounts) was replaced on
2026-12-08 by design E (rev 2, then rev 3, each run in the simulator) and on
2026-12-10 by **design G** (`models/printer/doorHandle/`: E rev 5
plus an ArUco marker plate; simulation numbers in
the numbers in `src/core/door.py`). G is one print:
a rail threaded from above onto the stock handle's strip and held by its shape
(cap, lip round the U-bend, spring-tongue pimples; no screws), two straight
arms, a straight bar printed in place round a 10 mm core, and a 100 x 100 x
1 mm plate on the rail's front face that carries the door's ArUco marker.
**The marker moved from the glass to the plate.** Nothing of G has been
printed or fitted; the door geometry is the original Core One STEP.

* **Model** (`models/printer/3d_printer.sdf`, `src/core/door.py`): visuals are
  the CAD meshes `models/printer/doorHandle/e_handle_{block,arms,hardware,bar}.obj`
  (metres, door_link frame, the +2.5 mm sim offset applied; the plate is in
  the block mesh, the "hardware" is the felt pad), generated once from the
  CAD and checked in (the generator is not in the repository: a backup is in
  a local backup outside the repository), in blue-green, plus the
  black and white ArUco tile (`aruco_1.glb`, regenerated for 74 mm by
  `//models/printer_markers:make_markers`) on the plate. Collisions: the rail
  as four boxes following its profile (block, a 12 mm slab under its 45 deg
  front face, a filler, the lip), two arms 0.119 x 0.016 x 0.012 at bar
  centre +-0.078245, the plate 0.100 x 0.001 x 0.100 at (-0.27695, 0.0400,
  0.20069), the bar 0.040 x 0.016 x 0.14089 on `crank_pivot`. Bar centre
  (-0.454, 0.0325, 0.166445); the gizmo runs from z 0.0822 to its cap, 2.5 mm
  above the door's top. door_link 0.928 kg, bar 0.045 kg (sim numbers,
  0b; the bar's inertia is its box's, about 1 % off the bored bar's).
* **Marker:** id 1, **74 mm** (the plate holds its 99.2 mm label; an 80 mm
  marker's label is 107.2 mm), centre (-0.27695, 0.0407, 0.20069) in the
  door frame (the plate's front face + 0.2 mm of label), facing out, upright
  with the door closed (`door.MARKERS`, frame `aruco_1`); config
  `door.marker_size_m` 0.074 and `door.markers[0].position` [-0.10295,
  0.2457, 0.47969] (printer frame, door closed). The old marker on the pane is
  gone (one tile, one frame). The bar's grasp point from the marker's centre
  is the CAD offset (-0.17705, -0.0082, -0.03424) m (`door.MARKER_TO_GRASP`,
  tested); the tree still reads the grip from the printer model's
  `handle_grip` frame after the printer pose is measured, which is the same
  point.
* **The bar is straight:** visual and collision not turned in its link; the
  closed-door world updates start `crank_pivot` at 1.0999 rad (63.0 deg, the
  radial approach's angle), so the fingers close across the 16 mm side.
  Approach azimuth -27.0 deg (door-test layout).
* **Look poses** (`door.look_joints`, `door.look_joints_fallbacks`): the
  marker moved 187 mm towards the free edge, 21 mm higher and 33 mm closer.
  Offline (the reBot FK, the camera mount of the cell, the door-test layout;
  scratch scripts, not committed): the primary pose still sees it, 0.40 m
  away at 19.7 deg incidence, 118 px, 186 px from the image edge (13.6..28
  deg with the printer 3 cm and 3 deg off), rays clear of the arms, bar and
  gripper; the old fallbacks F1 and F2 lost it off the image. The three
  fallbacks were re-tuned (Nelder-Mead over the joints: the old poses'
  viewpoints about the marker, 0.34 m away, marker centred, joints >= 0.3 rad
  from their limits): 26.7, 29.6, 25.3 deg, about 123 px, 16..42 deg with the
  printer 3 cm and 3 deg off, the arm 28 cm or more from the printer's and
  door's boxes. `LookPoseTest` (synthetic image at the primary pose): 19.6
  deg; p95 error at the grip point with 0.3 px corner noise 3.5 mm (10.3 mm
  with the pane marker, 0.36 m from the grip point).
* **Deviations from the CAD numbers:** (1) E/G were drawn on the real pane face
  (y 0.005), the simulated pane collision's outer face is y 0.0075, so the
  whole gizmo sits 2.5 mm further out (`door.E_SIM_OFFSET_Y`; bar plane
  y 0.0325, marker y 0.0407). (2) The rail's collision follows its profile
  instead of one hull box: with the hull, the first rev 3 run failed at the
  grasp (`move_robot` 10201, `gripper.gripper_right` against
  `printer.door_link`; the open right finger was 2.5 mm inside the hull,
  15.1 mm from the profile boxes offline, 14.85 mm in E's CAD check). The
  hinge pin (section 1) and the pane changes (section 2) are not applied.
* **Config:** `door.target_deg` 130, 52 waypoints (2.5 deg), fallbacks 115,
  90 and 60 deg. Setup tool: default marker 74 mm (5f.12).
* **Pull to open, no lift:** opening, the arm only ever pulls the bar; it
  never pushes it towards the printer, never lifts it and never brushes the
  plate. Closing pushes the bar only along an arc about the hinge and lets go
  short of closed, never pressing the door shut: the real arm's
  `build_close_door_tree` ([`research/REAL_ARM.md`](REAL_ARM.md#closing-close_door_bt)) runs the
  opening's arc in reverse and releases at `door.close_release_deg` (20 deg)
  for the magnet to finish; the simulated unload (5i) guides it back by the
  held bar and lets go at about 6 deg (`unload.close_release_deg`) for the
  self-closing hinge. The trees keep to it (opening arc about the vertical
  hinge axis, level grasp and back-offs with `pitch_deg` 0, back-offs along
  tool -Z; `src/behaviors/open_door.py`,
  `test_opening_pulls_the_bar_away_from_the_printer`). Not modelled: the push
  or lift damage, the ~30 N force limit.
* **Verified in simulation (2026-12-10):** `demo_open_door.sh 130`: exit 0,
  Gazebo door 129.31 deg, belief 129.5 deg, printer base moved 0.0 mm; the
  marker on the plate was found from the **primary look pose** on the first
  try (skill log: incidence 19.6 deg, ippe ratio 129, side 117 px,
  reprojection 0.03 px; printer at (0.8033, -0.0077), yaw 89.8 deg, true
  (0.800, -0.0064), 90); the bar turned to -79.9 deg on `crank_pivot` (from
  its 63 deg rest) during the pull. Each re-tuned fallback, run alone as the
  only look pose after a reset (target 10 deg): found the marker (26.6, 29.5,
  25.3 deg incidence, 123-125 px; printer within 2.1 mm and 0.1 deg) and the
  door reached 10 deg. Gazebo GUI screenshots: the gizmo, plate and tile on
  the closed and the opened door, the handle in teal/aqua, the marker black
  and white.
* **Not verified:** the `omts` cell with the new handle (shared printer
  asset); the grasp-width check (not built); the side
  clearances of 5f.8 and 5f.11 (7.5 mm to the printer's wall) were measured
  for the D handle and not recomputed; the accuracy figures of 5f.11 other
  than the corner-noise one; anything on a real printer or arm.
* **Consequences of the marker on the handle (design G):** built:
  the marker pose and size in `door.py`, the config and the skill parameter
  (1, 3, 8), the marker-to-grasp offset as a tested constant (1), the
  re-tuned look poses (2), the setup tool's 74 mm default and calipers-only
  check (3), the old pane marker removed (9c), the masses (9a), the plate's
  collision and the "do not brush the plate" rule (9b). Documented only: per
  printer ids and gizmo swaps (4); **a one-time calibration per printer**
  (door closed: read the marker, close the gripper on the bar, store the
  marker-to-bar offset in the printer's profile; again after the gizmo is
  refitted) (5, not built); matte label, quiet zone (6); read the marker
  with the door closed only, track the door by the arc (7: the tree already
  does); the detector has no depth or search-region limits to adjust (8).
  Not applicable in the simulation: 9d (the printer's own camera view), 9e
  (magnets), 9f (cleaning), 9g (heat). Also found: the handover gate of 5f.10
  ("marker-measured theta >= 90 deg") cannot read the door angle from this
  marker beyond about 60-70 deg (G.6 item 7); it needs another source (the
  arc, or a second marker); and `watch_printers_bt` reuses the first
  marker's pose for every printer, which G makes true by construction.

---

## 5g. Milestone 4: The Real reBot Arm (planned 2026-12-14)

Drive the real B601-RS from `//:rebot_solution` with the actuator_chain ICON
hardware module from `strang_prototype_icon`, behind a build flag, simulation
staying the default. It reverses the "no driver" decision in 3.1. Steps 1 to
5 are done (2026-12-15; step 3: `--//:rebot_hardware=real` deploys the module
on the realtime node; step 4: the real arm jogs and goes home, with a wrist
settling miss open; step 5: OMTS's gripper tool opens and closes the real
jaws by width, gripper type `icon_jaws`): the module image builds in OMTS, and OMTS's reBot
model, which was mirrored against the real arm (every joint axis had the
opposite sign), now follows the real arm's conventions and moves through its
named poses in simulation. Plan, steps and
open questions: [`REAL_ARM.md`](REAL_ARM.md). Steps 10 and 11 (2026-12-22,
simulation only): the real arm's pick, and then the door, pick and close, as
one tree that `omts_app --save_process` stores and the cluster runs, with the
joint sync, the jaws' hold check, target limits, a preplanned pick with a
back-out, and `cycle.with_door`
([`REAL_ARM.md`](REAL_ARM.md#the-pick-and-the-door-cycle-on-the-cluster-steps-10-11)).

---

## 5h. RealSense D415 pose estimation, and a measured cube in the simulation (2026-12-09 to 12-17)

**Status: done on real hardware for estimates (repeatability only), simulation
for the pick. Nothing here touches the arm or the printer.**

What exists (flags default to the Orbbec cell; `omts`, `lab_bb_01` and the
default reBot cell are unchanged):

* `//:perception_check_solution`: a camera, the NVIDIA pose estimator, the
  train service and known parts (three generated boxes in `models/perception_box/`,
  the 40 mm cube `ai.intrinsic.test_cuboid_40x40x40` and the test Benchy). No arm.
  `--//:camera=orbbec|realsense` picks the camera (the estimator's sensor ids
  follow it). The estimator's models are opt-in (`--//:perception_models`).
* The camera: `models/realsense_d415/` (scene object, hardware device, config;
  the colour optical frame is the origin; sensors 1 colour, 2 depth aligned to
  colour, 3 and 4 infrared). `configs/perception_check/realsense_device_config.textproto`
  holds the serial of the developer's D415: replace it with yours.
* The driver as a cluster service: `services/realsense_driver/` (see its README:
  what is built, the four patches, the pinned sources, the licences, the privileges
  it asks for). `--//:realsense_driver` (needs `--//:camera=realsense`; the
  combination with the Orbbec fails at analysis) adds the locally built bundle
  `ai.omts.realsense_driver`, from `--repo_env=REALSENSE_DRIVER_BUNDLE=<absolute path>`.
  Without the bundle only builds that use it fail.
* Tools (`research/tools/README.md`, "Camera tools"): `capture_camera`,
  `calibrate_scene` (camera height, pitch, roll and heading from a table and a
  wall in one depth image; refuses bad scenes), `calibration_to_scene` (the
  numbers for a scene update), `register_box` (one estimator per object) and
  `estimate_box`.
* The cube in the cell: `--//models/printer:layout=cube40` loads
  `configs/rebot/cube40.updates.pbtxt` (last, after the door files) and the
  printer moves behind the robot; `omts_app --config=configs/rebot/app_config_cube40.yaml`
  picks the cube and releases it on outfeed spot 0 (`research/REBOT_OMTS_APP.md`).
  The cube's pose is the real offset from the real camera copied by hand, not a
  hand-eye calibration; the camera pose in the sim was chosen for reach.

Measurements (D415, 1280 x 720, driver depth filters off; estimator SAM 3 prompt
"object on a table", confidence 0.25; repeatability only: there was no ruler or
protractor, so accuracy in mm and degrees is NOT measured):

| Part | Camera distance | Estimates | Centre spread | Rotation spread |
| :--- | :--- | :--- | :--- | :--- |
| Box 140 x 90 x 50 mm, flat | 0.47 m | 10 | about 1 mm | heading 0.6 deg |
| Cube 40 mm | 0.58 m | 6 | 0.3 mm along the view | 0.7 deg largest pair |
| Cube 25 mm | 0.58 m | 7 | 1.4 mm along the view | 3.9 deg largest pair; tilt from vertical 0.6 to 3.9 deg |
| Benchy (low-poly mesh) | about 0.5 m | 5 | about 1 mm | 1.6 deg; upright |

The "spread" of the cubes is the range along the view axis only. Height of the
40 mm cube's centre above the table (20 mm expected): 18.1 mm in the first
session and 19.3 mm in the session run with the driver as a service (the
cube had been moved in between). In the sim demo (2026-12-10, with the
estimator's models, the earlier asset `ai.omts.perception_box_40x40x40` and
`view` at x 0.2375) the simulated estimate put the grasp frame 0.1 mm from
where the cube was placed (earlier variants 0.2 mm; sim against sim, not
accuracy). The current layout (`ai.intrinsic.test_cuboid_40x40x40`, `view` at
x 0.238) was not re-run with the models (UNVERIFIED).

Findings:

* **Keep parts at least 0.5 m from the camera at 1280 x 720.** The stereo depth
  measures nothing closer than f x B / 126 px = 895.7 px x 55 mm / 126 = 0.391 m,
  and coverage falls off before that (on the table about 80% at 0.50 m, 60 to 65%
  at 0.40 to 0.44 m, 33% at 0.38 to 0.40 m). On the cubes at 0.40 to 0.44 m only
  3 to 30% of the pixels had depth and the estimates drifted (17 and 54 mm ranges
  along the view; the 25 mm cube 4 to 10 deg off vertical). At 0.58 m the coverage
  was 97 to 100%. A closer view (the wrist camera) needs depth at 848 x 480
  (limit not measured: about 0.26 to 0.31 m by calculation), a disparity shift
  (unchecked through the adapter) or a D405.
* The 25 mm cube is marginal even at 0.58 m; do not treat it as validated.
* The 40 mm cube's steady 2 deg tilt may be the calibration (the wall and table
  planes were 88.9 deg apart; `calibrate_scene` now refuses that unless
  `--level_table` says the table was checked with a spirit level) or the cube;
  unresolved. Yaw accuracy against a
  protractor is unmeasured.
* The platform sends the old rmw_zenoh attachment format; Lyrical's 0.10.6
  reads only the new one, so the driver patches it (`services/realsense_driver`).
  The cluster admitted the privileged pod with the `/dev/bus/usb` hostPath.
* A deploy removes registered estimators: run `register_box` after each deploy.
* A `perception_check_solution` deploy needs `--//:perception_models` for the
  estimator to start: its config names the three model assets, and the service
  does not start with a model dependency unresolved (from the comment in
  `configs/perception_check/nvidia_pose_estimator_config.textproto`; not
  re-checked on a cluster with the shortened override, UNVERIFIED).
* `estimate_box --symmetry N` (`research/tools/box_pose.py`,
  `nearest_symmetric`) folds only turns about the object's own z axis. A cube
  is also symmetric about x and y; an estimate that comes back turned 90 deg
  about one of those is not folded and shows as a large rotation spread.

Open / not done: mounting the D415 on the arm and calibrating it to the robot;
the Jetson (arm64) build is configured but not build-tested; publishing the
driver bundle (a local build, not published); accuracy against a ruler and
protractor; a depth pipeline check at 848 x 480.

## 5i. Explore and unload: one command from a blank belief to a closed door (2026-12-17/18; simulation only)

**Status: done in simulation. Nothing ran on the real arm, printer or camera.**
How to run it: `tools/printer/README.md`, "Explore and unload". The goal is
the real reBot: that needs the real D415 perception (5f.11) and camera or
joint checks in place of the Gazebo ones, and the first real run is planned
only with a part the perception is set up for (one of `unload.parts`). The
status step reads the printer right after the scan, with the door shut and
the arm outside, lowers a finished print's bed once, and waits (every 15 s,
`--wait_ready_min`, default 60) while the printer prints, cools or lowers
the bed; only `ready_for_unload` opens the door.

**Real arm (`--real_arm`).** The decisions
already came from the belief world; Gazebo was read only as a sensor for
what a real cell does not measure (the door angle, where the part is) and as
a check of perception against the truth. With `--real_arm` the world is
assumed from the belief: the door where each tree left it (the opening
swing writes its angle), the camera's handle angle before closing, the
release angle after the closing arc, shut once let go (self-closing hinge);
the checks against Gazebo (restore agreement, part pose, rise, hold, place)
are skipped and said so. It is required on a real deployment and rehearses
that run in simulation. Rehearsed on the local cluster (2026-12-22, unload
cell, `--real_arm --skip_status`, Gazebo never read): every step passed,
exit 0: door assumed 115 deg after opening, the camera's handle 113.9 deg
(bar agreeing within 0.00 deg) taken as the door, closing arc planned with
47 waypoints, door assumed 6 deg at the release and 0 once let go. Gazebo,
read only afterwards: door -0.0 deg (belief 0.0), the cube at (0.301,
-0.505, 0.020) m, 5.5 mm from outfeed spot 0, resting. Open: the reBot ICON hardware module, the
real D415 perception, and what a real failure leaves (a door that did not
follow the arm is not seen until the camera looks for the handle).

`//tools/printer:unload_printer` starts from a belief world without the printer
or parts and fills it as the wrist camera finds them: it scans for the door's
marker from fixed joint poses, spawns the printer at the measured pose, opens
the door, identifies the part on the bed, picks it, lifts it 20 mm to unstick
it, takes it out level, places it on the outfeed line, finds the handle again
and guides the door back, letting go at about 6 deg so the hinge closes it.
Each step is its own executive operation; the host checks the result against
Gazebo before the next step and stops at the first failure with that step's
exit code (README table). This is the documented exception to "one tree"
(docs/ARCHITECTURE.md).

What it needs, all opt-in (default cells unchanged; behavior trees of the
existing configs compared identical before and after):
* `--//:camera=realsense` now also puts the D415 on the reBot's wrist
  (`configs/rebot/wrist_camera_d415.updates.pbtxt`, mount collision box
  `models/realsense_d415_mount/`) and adds `create_object` and the two new CPU
  skills to `rebot_solution`.
* `--//models/printer:layout=unload` (printer at d = 0.75 m on `rebot_ground`,
  one part on the bed), `door=closed`, `hinge=self_closing` (a closing torque
  only below about 15 deg, as the user describes the real hinge; the torque,
  0.4 N m, is an assumption).
* `ai.omts.locate_known_part` and `ai.omts.locate_door_handle`
  (`skills/perception/`): depth-based, CPU only, no learned model. They replace
  the NVIDIA estimator for this flow because the development laptop's GPU has
  8 GB and the estimator needs 16 GB plus the SAM 3 export.
* `configs/rebot/app_config_unload.yaml` (`unload:` section); poses and limits
  from an offline geometry study with the real D415 mount.

Decisions (user): the camera is a D415 on the standard reBot mount, 30.7 deg
down; the first scan uses fixed poses known to be clear (the planner does not
know the printer yet); the arm closes the door by guiding the bar and lets go
at 10 deg or less, never pressing it shut; after release an open door may
drift from 90 to 180 deg, so the angle is measured again before every step.

Results (Gazebo truth, independent reader): cube 6 of 6, Benchy 2 of 2,
80x20x40 block 1 of 1, about 130 s a run; part rises 20.0 mm, lands within
6 mm of its spot at rest height; door released at 4.4-6.2 deg and closed to
0.0. Refused cleanly: empty bed, part outside the reachable bed region, printer
5 cm off, door past 122 deg. Ctrl-C stops within 0.3 s and lets go of the
handle (a second Ctrl-C during the release waits for its end); an
unplannable opening lets go too. Closing after drift works from 95
to 121 deg. Perception on 28 simulated captures: all correct, within 1 mm and
0.4 deg (synthetic noisy depth: 192 of 192, p95 0.8 mm, 1.4 deg).
After the user's first run (2026-12-18) the opening no longer returns to the
start pose after the scan: `build_open_door_tree(move_to_look=False)` plans
the pre-grasp from the scan pose that found the marker; 2 of 2 full cube runs
passed (door 114.2 deg, part 5.6-5.7 mm from its spot, door closed to 0.0).
Closing from 90 deg (2026-12-18; the user: the real hinges hold the released
door at 90, and opening to exactly 90 or to 130 is not possible at d 0.75: at
90 the back-off has no IK, at 130 a finger touches the door on release, so the
opening stays 115). Near 90 the bar is ~0.22 m from the base and the radial
tool puts the wrist centre on joint 1's axis (1.2 mm at 90), so the straight
approach to the bar crosses the singularity. Below 93.5 deg the closing arc
points the tool away from a side origin, root (-0.19, 0.095) at the nominal
printer, written in the printer's frame (`unload.close_low_*`, frame
`door_close_low_origin`); its own shoulder singularity is at 52.05 deg
(`close_low_avoid_deg`). Offline (analytic IK and FCL, real meshes): approach
continuous at 88-94, held swing clear by >= 19.7 mm, release at 6 deg clear by
19.4 mm; 2 cm off and the swing jumps branches near 50 deg. Gazebo, drift
test: 88, 90, 92.5, 93, 93.4 closed with it, 93.6, 94 and a normal run with the
radial origin; 94 with the side origin failed to plan (margin 0.01), hence the
switch at 93.5. The 100 deg fallback opening (as the only target): 3 of 4
runs passed (one full run exit 0, two to the bed look); once the move to the
bed view failed the planner's own validation ("Trajectory failed validation",
gripper_right vs crank_handle; exit 15), a sampled path, not the geometry
(offline the fingers clear the handle by 46 mm after the back-off).

Learned:
* Opening to 130 deg at d 0.75 leaves no room for the fingers to open: 115 deg
  (fallback 100). Closing reaches only 122 deg or less on one IK branch.
* The usable bed region is small: lateral +-3 cm, depth -3..+9 cm from the
  bed's centre, and the part's yaw must follow its lateral offset.
* The tool-axis retract after a lift hits the mid rail with the D415: lift
  straight up, then retract level along the printer's +y.
* Closing passes a shoulder singularity at door 85.2 deg: waypoint layouts keep
  about 1 deg from it, each planned before the door is touched (as exactly
  the guide's two `move_robot` calls, chained in one `preplan_motion`; only a
  FAILED plan tries the next layout), and the door is measured again just
  before the grasp. The belief gripper's fingers do change on a close
  (0.05 to 0.0), so the arc is planned with them open and runs with them
  closed: the only difference is the space between the fingers, where the
  (excluded) bar is.
* Solution-reported Gazebo joint values are stale (last reset); only Gazebo's
  pose stream is live. Gazebo grows about 0.5 GB per run (restart it every ~15).
* A belief-only delete leaves Gazebo intact; `start_from_world_state=INITIAL`
  restores both and parks the arm in about 2.4 s.
* The marker scan reads the printer 3.5-4.5 mm too far in simulation (a 0.8 %
  range scale from corner detection on rendered images).

Open: an occasional planner validation failure on the move to the bed view
after the 100 deg fallback opening (1 of 4; no retry), closing below 88 deg
(not tried), the side origin's
sensitivity to the printer's pose, no park after a stop before the grasp, nor after a release with the door left part way
(an interrupted swing at 68 deg: the arm stays backed off), the fingers forced open at about 64 deg on every
held swing (a risk for a real gripper), the 17 mm lateral camera offset's sign
(inferred from a picture) and the mount box (no CAD), real D415 depth (edge
bleed, the gripper blocking the view), the real hinge's torque, and everything
on hardware.

**Merged with the real-arm door work (2026-12-23).** `feat/rebot-real-door`
(5g, [`research/REAL_ARM.md`](REAL_ARM.md#4-door-open-and-close)) came in
with the measured door and the real arm's conventions; this flow keeps
running in its own build variant. What changed for it, and what is open:

* **The door.** The model now has the measured hinge (pin moved, door 3.7 mm
  lower, `door.DOOR_SHIFT`), the joint convention q = pi/2 - theta (closed at
  1.5708) and the real door's 90 deg stop (`door.Q_LOWER` 0), in every
  variant: `hinge=self_closing` keeps the measured 0..90 range (the merge's
  widening to 180 deg and `door.hinge_open_q` were removed).
* **Retuned to the 90 deg stop (2026-12-23).** The unload opens to 90 in one
  swing (`door.target_deg` 90, no fallback, 36 waypoints); the handle search,
  `CLOSE_MAX_DEG` and the drift check cover 75..90 (`unload_flow.HANDLE_DEG`,
  `explore_unload.HANDLE_SEARCH_DEG`, `door_handle_pose.Search`); the side
  origin first applied to every closing, then gave way to the reversed
  opening arc (below). `unload.close_release_deg` stays 6. `ARM_START_TOL_RAD` is 0.06: the real
  arm rests with joints 2 and 3 at 0.05, the simulated deployment at 0.
  * Opening: with RADIAL alone the door reached 89.2 deg in Gazebo, then the
    60 mm back-off failed ("Could not compute the IK", exit 14): the bar is
    beside the base (root (0.076, 0.197)) and the back-off ends with the wrist
    centre on joint 1's axis (0 mm). `door.end_angle_to_radius_deg` -140 ends
    the grip's turn from about 75 deg: tool azimuth 37 deg instead of 69 at
    the stop, wrist 112 mm off the axis. Offline (analytic IK, real limits,
    2.5 deg steps): continuous, steps up to 0.47 rad, margin 0.07 rad (joint
    4); -135 and -145 jump branches or keep 0.02 rad. Side origins for the
    opening all jump branches near 50 deg.
  * No handle look (`handle_look_joints: []`): no wrist-camera pose within the
    real limits sees the bar at 85-90 deg from beyond the D415's 0.45 m depth
    minimum with the bar above the gripper rows (`ignore_rows_from` 480); the
    best in-limit views pin joints 2 and 4 at their bounds and keep the bar at
    rows 580-620; the old look at 100-180 deg had it at row ~636, 0.40 m. The
    flow then takes the door from the world reading (Gazebo, or where the
    opening left it on `--real_arm`) and the bar from the door model; with
    looks configured the camera path is unchanged (unit-tested).
  * Gazebo (unload cell, `--skip_status`): restore, scan, spawn, open (door
    89.3 deg), bed look, pick (rose 20.0 mm), place (5.9 mm from spot 0) and
    find_handle passed, so the pick has room with the door at its stop. The
    `--real_arm --skip_status` rehearsal (GZ env unset) passed the same steps
    (door assumed 90). Both stopped at guide_door, exit 20, the door
    untouched: the closing pre-grasp at 90 deg has no IK. The side origin
    (root (-0.19, 0.095)) was solved with the old limits; under the real ones
    its grasp keeps 0.002 rad to a limit. Offline, no single side origin
    (root x -0.5..0.1, y -0.5..0.3) gives a closing arc from 89.3 deg that is
    continuous within the real limits (joints 2, 4 and 5 at their bounds near
    49 and 23 deg). After the failed approach no park could be planned either
    (the arm stays at the outfeed, the open door beside the base).
  * Closing by the opening's arc in reverse (2026-12-23). The guide writes
    the opening's own arc again (`open_door.build_approach_handle_tree`: belief
    door set closed, `generate_arc_frames` from 0 to the measured angle with
    the same radial origin and the capped grip turn, belief door put back),
    goes to its retreat (where the opening's back-off ended), grasps its last
    waypoint (LINEAR) and swings back through the waypoints (blended JOINT) to
    the one nearest `unload.close_release_deg` (`door.reverse_release`; never
    the grasp or the closed door). Layouts: steps of at most 2.5 deg, those
    letting go within 0.25 deg of 6 first, fewest first (`door.reverse_layouts`;
    at 89.4 deg: 43, 44, 45 waypoints, letting go at 6.24, 6.10, 5.96 deg).
    The held corrective step keeps its own short arc (`door_close_held_n*`).
    The side origin (`unload.close_low_*`, frame `door_close_low_origin`) and
    `close_avoid_deg` are removed: the reversed arc plans where the opening did.
    Parks (leave_handle, release) try the straight joint move, then one the
    planner routes around the open door (`motion_type` ANY).
  * Gazebo, unload cell, `--skip_status`: exit 0. Door opened to 89.4 deg,
    part rose 20.0 mm, placed 5.8 mm from spot 0, the closing planned with 43
    waypoints (door +0.00 deg from its measurement before the grasp), let go
    at 6.1 deg, the hinge shut it: door 0.0 deg (Gazebo), arm parked.
    `compare_worlds` after: door belief 0.0, Gazebo -0.0 deg; printer 4.4 mm
    (the scan reads it slightly far); parts under their original names in
    Gazebo.
  * `--real_arm --skip_status` rehearsal (GZ env unset, fresh deploy): exit
    0. Door assumed 90.0 after the opening, the closing planned with 44
    waypoints, let go at 6.1 deg (assumed), then 0 (the hinge). Gazebo after:
    door -0.0 deg (belief 0.0), cube at (0.302, -0.506), 5.8 mm from spot 0.
  * `sync_door`'s live sync (`DoorSync`) and `gazebo_door_deg` clamp at
    90 deg.
* **Two release angles, one per closing.** `door.close_release_deg` (20 deg,
  on an arc waypoint) is the real cell's `build_close_door_tree`
  (`close_door_bt`): its magnet shuts the door. `unload.close_release_deg`
  (6 deg, in [3, 10]) is this flow's guided closing on the self-closing
  hinge. The closing tree checks its release against the arc
  (`open_door.check_close_release`), not `DoorConfig`, so `open_door_bt
  --target_deg` works on the real cell's config.
* **The arm's joint signs and limits.** Every reBot joint axis was flipped to
  the real arm's (q_new = -q_old) and the real arm's limits apply in every
  cell, simulation included. The unload's joint poses are negated; the ones
  that fell outside the limits were re-solved offline for the same camera
  position and axis (scan 3 and the former scan 5, the camera rolled 4.7 and
  3.2 deg) or dropped: scan_4_below (joint 6 at 2.877; only a 57 deg roll
  and another arm configuration see the same) and the handle looks (the
  90-100 deg one had joint 4 at -1.570; at the 90 deg stop none is left, see
  the retune above). The scan poses and bed view A ran in Gazebo on
  2026-12-23 (marker found, part located); `test_unload_support` checks they
  are within the limits.
* **The wrist D415s.** `--//:camera=realsense` on the simulated arm mounts
  PR #17's `wrist_camera` (studied mount, 30.7 deg); on the real arm, with
  `--//:realsense_driver`, it is `realsense_camera` at the mount measured
  from the STL (30 deg, about 15 mm from the other). Never both in one build. Open: one
  instance name and the measured mount for both; the unload config names
  `wrist_camera`, so the real arm's build needs the name changed.
* **Two post-grasp lifts.** `cycle.post_grasp_lift_meters` (the real arm's
  cube pick: a lift in place of the retract) and `cycle.lift_after_grasp_m`
  (a lift before it); the config refuses both, and this flow passes neither
  (it lifts with `unload.lift_m`).
* **The default cells' door.** Their open door (q 0) is now 90 deg open
  instead of 180, so in the default reBot layout it points at the robot.
  Open: run `omts_app` on the default cells to check it.
* **cube40.** With the real arm's limits the measured cube's grasp keeps
  0.19 rad to a limit (it was over 0.3): `test_cube40_reach` asks 0.15. Over
  the +-10 deg yaw sweep the margin falls to 0.04 rad (-10 deg) and 0.006
  rad at the face swap: reachable, but the test now asks only that (0.15
  before). Open: re-solve the cube's view or grasp for the real limits.

## 6. Findings

### 6.1 reBot top-down reach (checked offline, 2026-10-20)

Method: sample 300k random joint configurations within the URDF limits, and
keep those where the tool (`gripper_end`, the TCP in Seeed's MoveIt config)
points within 14° of straight down. Horizontal reach is measured from the base
axis; tip height from the base frame. Self-collision is ignored.

| Tip height above base | Top-down horizontal reach |
| --- | --- |
| −0.10 m | ~0.05–0.55 m |
| 0.00 m | ~0.02–0.52 m |
| +0.10 m | ~0.06–0.49 m |
| +0.20 m | ~0.16–0.36 m |

* Both RS URDFs below agree within a few centimetres.
* The wrist roll (`joint6`) turns exactly about the approach axis, with
  ±3.14 rad of travel, so top-down grasps at any yaw work.
* Maximum reach in any orientation is 0.78 m, consistent with Seeed's 754 mm
  figure.

So the gripper can point roughly down (within 14°) over about half a metre
around the base, at bed heights near the base. That is wider than the SO-101's
0.32 m, so reach is not a concern for milestone 1.

Step 1b refined this: pointing **exactly** straight down works over a narrower
band, about 0.25–0.40 m out at 0–0.15 m up, because `joint4`'s upper limit
(1.69 rad) runs out first. Intrinsic's motion planner reached the two demo
frames inside that band (0.30 m out, 0.05 m up). Size the bed position and
grasp heights to that band, or allow a few degrees of tilt.

### 6.2 reBot gripper finger limits

Seeed's RS URDF (identical in reBot-DevArm, reBotArm_control_py and
reBotArmController_ROS2, apart from mesh paths) gives the two fingers different
travel: 0–0.05 m and 0–0.0715 m, with no mimic tag.

Seeed's [reBot-Isaacsim](https://github.com/Seeed-Projects/reBot-Isaacsim) repo
(MIT) fixed this in its RS URDF, `urdf/00-arm-rs_asm-v3/urdf/00-arm-rs_asm-v3.urdf`
(commit of 2026-08-02):

* 0.0715 m was an authoring error. Both fingers use the same mesh, their axes
  are exactly opposed, and the real gripper is one motor driving two racks
  through one pinion, so the fingers move 1:1. Both are now 0–0.05 m, a
  50 mm stroke per finger, matching the motor's calibrated travel.
* Finger effort and velocity are derived from the motor (1904 N, 0.243 m/s)
  instead of placeholder values.
* The 1:1 coupling is authored in the repo's USD and MuJoCo models, but **not**
  as a `<mimic>` tag in the URDF. Our sim model has to add the coupling.
* The same commit documents real-gripper measurements (backlash about ±0.37 mm)
  and Python SDK pitfalls worth reading before hardware work.

That URDF also uses a different sign convention for `joint2`/`joint3`
(−3.14–0 instead of 0–3.14) and slightly wider `joint4` limits. The reach is the
same either way. **Use the reBot-Isaacsim RS URDF as the base for the sim model,
add a finger mimic, and confirm the joint conventions against Intrinsic's
hardware support once it exists.**

---

### 6.3 Getting a non-UR arm into ICON, and fallback arms

From the arm comparison done before the reBot was chosen (removed
2026-10-30; the full comparison is in git history at `6f15cc8`). It matters
again if ICON support for the reBot does not materialize or another arm is considered.

* **The path for a third-party arm.** ICON accepts a non-UR arm through its
  ROS 2 bridge, `icon_hwm_controller`, which needs a `ros2_control` hardware
  plugin for the arm (intrinsic-core `ros2_bridge_tutorial.md`). The bridge
  runs in lockstep with ICON, carries arm joints only (the gripper is
  commanded outside ICON), and targets ROS 2 Kilted. Without a working
  plugin, the fallback is a custom real-time ICON hardware module in C++,
  weeks of work. The arms therefore differ mainly in how much driver work
  comes first: vendor-maintained, community-maintained, or none.
* **reBot driver risks, if we had to drive it ourselves.** The only
  `ros2_control` plugin is the community
  [`robstride_ros2_control`](https://github.com/s2015-turtle/robstride_ros2)
  (MIT), tested only against a simulated motor. Open: it has never run on
  hardware; it passes CAN frames as ROS messages through `ros2_socketcan`,
  not built for hard deadlines (the bus itself should allow about 500 Hz for
  seven motors at 1 Mbit/s); the gripper is a seventh motor on the same bus,
  and only one process can own the bus, so it must run in the same plugin;
  and the motors must use RobStride's private protocol (Seeed's configuration
  suggests they do). Seeed's own ROS 2 stack drives the real arm from a
  Python node; its `ros2_control` setup is a MoveIt stand-in.
* **Fallback arms.** UFactory Lite 6: the only low-cost candidate with a
  vendor-maintained plugin
  ([`xarm_ros2`](https://github.com/xArm-Developer/xarm_ros2), no Kilted
  branch yet; its gripper is outside `ros2_control`, so it needs its own
  `GripperInterface`), closed hardware, about twice the reBot's price.
  SO-101: by far the cheapest, open hardware, a generic Feetech plugin, but
  five joints, a pivoting jaw that does not self-centre, and ±3–5 mm
  (estimate). Ruled out: Annin AR4 (60 Hz serial driver, backlash),
  OpenMANIPULATOR-X (no wrist roll, so no top-down grasps at any yaw), AgileX
  PiPER, Interbotix and ARX X5 (no usable `ros2_control` driver), and larger
  vendor-supported arms (two to five times the price for capability a print
  does not need).
* **What the arm has to do,** for any replacement: pick parts of tens of
  grams (the gripper counts against the payload), grasp top-down at any yaw
  (a wrist roll), work without a force-torque sensor, and stay low-cost and
  preferably open hardware. Accuracy has no fixed requirement; the gripper's
  sideways slack and its margin above the bed set it.

## 7. Unverified Items

Check these before building on them.

* **Getting images back to the host through Intrinsic.** Triggering a
  capture from a host script works (the `capture_images` skill, and pose
  estimation; `REBOT_OMTS_APP.md`, Debugging), but the images were viewed on
  Gazebo's camera topics, never returned to the host through Intrinsic
  (`tools/calibration/sample_calibration_poses.py` still sets
  `camera = None`). The study avoids it by reading the printer's camera
  directly.
* **The printer door past about 136 deg (unresolved).** The simulated pane
  passes into the printer's right wall from 136.3 deg, and `door=open`
  puts it about 10 mm inside the wall; see 5f.10.
* **The printer door on real hardware.** Door opening is verified in
  simulation only (5f.9); the model's door, handle and marker are not checked
  against the Prusa Core One+ (Gen 2), and a swing failing mid-motion was never
  run in simulation (5f.10).

* **5h: the RealSense D415 path (2026-12).** Nothing on a real arm or
  printer; the camera measurements (5h) are repeatability only. The driver
  image was built and tested only with docker 29 on amd64: no podman build (the
  Dockerfile's `RUN --mount=type=bind,from=` and `--build-context` are
  untested there) and no arm64 build or run. The pick of the measured 40 mm cube
  ran only in simulation: on 2026-12-10, with the estimator and its models, the
  simulated estimate put the grasp frame about 0.1 mm from the placed cube
  (5h), but with the earlier asset `ai.omts.perception_box_40x40x40` and `view`
  at x 0.2375. The current layout (`--//models/printer:layout=cube40`, with
  `ai.intrinsic.test_cuboid_40x40x40` and `view` at x 0.238) was not re-run
  with the models (UNVERIFIED). The estimator config override of
  `perception_check_solution` (`intrinsic_runtime`, the three model names,
  `foundation_pose` and `sensor_routing`; everything else comes from the
  default's merge) was analysed by Bazel but never deployed to a cluster after
  it was shortened, so whether the service starts with it is unverified.

* **5i: explore and unload (2026-12).** Simulation only. The geometry
  (scan, bed and handle-look poses, lift, retract, reach limits) comes from an
  offline study with a box model of the D415 mount; the camera's lateral
  offset sign is inferred; the self-closing hinge's torque is assumed; the
  status step and `--printer` were run only through the registered-printer
  fallback; nothing ran on a Jetson. The status step lowers the bed first when
  the printer service has an unload height (research/PRINTER_SERVICE_HANDOFF.md
  4.3); tried against the mock printer only, and the simulated bed does not
  move.

---

## 8. Housekeeping

* **Local fixes for `20261012.0`:** written when OMTS pinned that release;
  it now pins `20261022.0` (`50927e35`, #169). `b7cc503` (no camera args to
  `estimate_pose_multi_view`) is no longer a local fix: upstream made the same
  change in #157. `c98d44a` (attach and detach via the robot, on this branch
  as `828bbf3`) works around `attach_object_to_robot` parenting to the
  reference's final entity. The pinned release includes `3d137157`, which
  attaches to a gripper's base entity again, so the workaround is now
  optional, though still correct; going back to attaching via the gripper is
  untested.
* **Upstream gap, still open at `48be90d`:** the solution does not declare
  `dio_wait_for_input`, so `DioCncMachine.build_wait_cycle_complete_task`
  sleeps and never checks the input (study section 1).
* **Abandoned draft:** an early draft of the study was started as a Claude Doc
  (`https://claude.ai/code/artifact/3ea4bddf-2151-46ba-b2d6-65779142ea43`),
  with only two sections filled in. The Markdown study replaces it; it can be
  deleted.
