# Handoff: 3D Printer Tending

Current state and plan for the printer-tending project, so work can continue on
any machine. The printer-side design is [`PRINTER_UNLOADING.md`](PRINTER_UNLOADING.md).
This file records what has been decided and what to do next.

---

## 1. Where Things Are

| Item | Location |
| --- | --- |
| Repo | `https://github.com/intrinsic-opensource/intrinsic-omts-3d-printing`, branch `added-rebot-solution` |
| Research commit | `fbb9606` "Printer unloading viability research", on top of upstream `main` at `48be90d` (#151). Upstream has since been merged in through #156. |
| Printer design notes | `research/PRINTER_UNLOADING.md` (trimmed 2026-10-22; the full feasibility study, including the SO-101 evaluation, is at commit `6b33ad7`) |
| Arm comparison (decided) | Summarized in section 6.3; the full comparison (`ARM_SELECTION_REQUEST.md`) is in git history at `b5b4eee` |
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
did the same round trip with perception; it is in git history (`42fcafc`).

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
| **Arm: Seeed reBot Arm** | Replaces the SO-101 plan (study section 7, at commit `6b33ad7`). The B601-RS is the working assumption until the variant is confirmed. |
| **ICON support for the reBot is expected from Intrinsic Core** | Hardware only, likely for the B601-RS. This project does not write or validate a driver; the community-driver risks (section 6.3) apply only if that changes. The simulation model is ours to build. |
| **Target compute: NVIDIA Jetson (Orin or Thor)** | ARM64 support is expected. Seeed sells reBot kits bundled with Jetson Orin or Thor. |
| **Simulation first** | Hardware waits for ICON support for the arm. All milestone 1 work runs in Gazebo (`--operation_mode=sim`). |
| **No target printer yet** | The target printer stays undecided. Milestone 1 started in an empty cell; a stand-in printer joined in step 2a, and a Prusa Core One model replaced it in step 3c-2 as the cell's printer for now. |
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
   geometry (step 3c-2); whether the Prusa is the target is undecided. Needed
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
* The printer replaces the wall obstacle from `be64fe5`, whose placement was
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
* **Prusa model notes:** its `bed_joint` is prismatic along Y, while a Core
  One's bed moves along Z (nothing moves it yet). `frame.obj` is a 29 MB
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
* **Fix the Prusa model's `bed_joint`:** prismatic along Y, while a Core
  One's bed moves along Z (step 3c-2). Nothing moves it yet; needed before
  the cell drives the bed.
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
    `--setup rebot`, which applies every `configs/rebot/*.updates.pbtxt`.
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

## 5e. Printer LAN telemetry and readiness skills

This work continues on `feat/prusalink-skills`, based directly on
`origin/rebot-parameters`. It is independent of the door-hinge feature.

* **Done: service.** `ai.omts.prusalink` is part of `rebot_solution` (on by
  default; `--no//:printer_service` leaves it out). It reads a PrusaLink
  printer over Digest: the one given by `--//:printer_url`, `--//:printer_username`
  and `--//:printer_password`, or, with none given, the disposable mock
  printer `tools/mock_printer`, found on the cluster's host, with the route
  logged and shown in `/healthz`. (Until 2026-11-12 the mock lived inside the
  service; it no longer does.) HTTP and typed gRPC expose telemetry.
* **Done: stateless skills.** `ai.omts.read_printer_status` returns a fresh
  snapshot/readiness decision. `ai.omts.wait_for_printer_ready` waits for a
  specified job to finish and cool **strictly below 30 C**, returning READY
  or TIMED_OUT. Faults, missing/changed jobs, and invalid telemetry fail
  explicitly. Polling is cancellable. Neither skill moves the robot.
* **Demo and runbook:** [`tools/printer/README.md`](../tools/printer/README.md)
  ("Step by step"); the service in [its README](../services/prusalink/README.md).
* **Learned:** execution success is not readiness. Reads may succeed while
  printing; a normal wait timeout succeeds with TIMED_OUT and readiness false.
  Service health is independent of upstream printer faults. The current SDK
  needs an explicit compatibility allowlist for these equipment manifests;
  details and removal condition are in the runbook.
* **Verified:** all 24 repository test targets, complete Bazel analysis,
  service/skill bundles, and CI lint pass. On the existing reBot simulation,
  Executive reads followed PRINTING -> FINISHED at 30 -> FINISHED at 29;
  wait completed with READY only after cooling. Normal timeout, upstream
  failure, changed-job failure, and cancellation were also exercised.
* **Next small demo:** compose a guarded wait -> pick, with a persistent
  per-job consumption guard, a fresh recheck, and independent motion safety
  checks. The current `omts_app` remains unchanged and is **not** printer-gated.
  Real LAN printer/firmware authentication compatibility remains unverified.

## 5f. What the printer will print, rebuilt from its G-code (2026-11-11)

Goal: while a print runs, know the printed shape and pose to train a pose
model for the bed at the end. The printer is the only part guaranteed to be
in the system, so nothing here may depend on the slicer. The first attempt
(a PrusaSlicer post-processing hook that saved the exact STL from the project
3MF) needed the slicer; it was **removed on 2026-11-13**, with its test and
fixtures, once the service built the model from the printer's own G-code.

* **Done: `tools/printer/gcode_to_stl.py`.** Rebuilds a compound STL from a
  `.gcode` or `.bgcode` alone. Each extrusion becomes a box (length x
  `;WIDTH:` x `;HEIGHT:`), grouped by `;TYPE:`; `by_type/` splits supports,
  perimeters, infill. Decodes binary G-code (heatshrink + MeatPack) in pure
  Python; handles G2/G3 arcs (the Core One profile emits ~4,700 of them per
  job) and spaces-stripped MeatPack lines. Checked on a real Core One L job:
  binary and ASCII exports give identical toolpaths (56,088 segments, 153
  layers), and the model's solid types sum to ~514 mm3 against the STL's
  518.9 mm3.
* **Done (2026-11-12): the service reads each job itself.** The flow is
  linear and needs no slicer: a file is uploaded to the printer (PrusaLink
  `PUT`, `Print-After-Upload`); the service's `JobWatcher` polls
  `GET /api/v1/job` every 2 s; a job not read before (job id, file name, size
  and file time) is downloaded from `file.refs.download`, checked and
  converted by `gcode_to_stl` into `<storage>/jobs/<id>_<name>/compound.stl`,
  served at `GET /v1/jobs/<id>/model.stl`. The skills `ai.omts.read_job_model`
  and `wait_for_job_model` report `NO_JOB`, `DOWNLOADING`, `CONVERTING`,
  `MODEL_READY` or `MODEL_FAILED`, so a later process can start on
  `MODEL_READY`; `read_printer_status` and `wait_for_printer_ready` give the
  unload signal as before. The same model sent again is a new job whose
  conversion is copied when the SHA-256 matches (`reused: true`); a file that
  is not G-code ends as `MODEL_FAILED`; a restart does not re-read jobs.
  Replaces `tools/printer/pull_job_stl.py` (removed). The `/raw` path comes
  from Prusa's OpenAPI spec; the file `GET` itself returns metadata only.
* **Done: the mock printer is separate.** `tools/mock_printer/mock_printer.py`,
  one file, standard library, a live in-place screen, automatic print and
  cooling timing, spec-conformant uploads (409 while printing, `Overwrite`).
  Checked against the spec text, not a real printer.
* **Verified (2026-11-12), on the local k3s cluster after a redeploy:** the
  service found the mock at the pod's gateway `10.42.0.1:18081`;
  `wait_for_job_model` returned READY with the STL (33.6 MB, 153 layers)
  after one `curl` upload; `wait_for_printer_ready` returned READY at 28.2 C
  after the job finished and cooled; the STL was fetched through the ingress;
  a resend was `reused`; a non-G-code file gave `MODEL_FAILED` and the wait
  failed; a stopped mock gave `printer_not_found` (502) with the model still
  served, and the service recovered when the mock came back.
* **PrusaSlicer 3.0.0-alpha14 (read, not built or run):** still uploads only
  G-code (`PUT /api/v1/files/...`, `Content-Type: text/x.gcode`,
  `Print-After-Upload`, `Overwrite`); never a 3MF. `;TYPE:`, `;WIDTH:`,
  `;HEIGHT:` and the role names are unchanged; libbgcode is pinned to the
  same commit as 2.9.7. New: `;MOVING_UNRETRACT_START/END` (wipe-tower
  de-retraction while moving; the parser skips it), a Prusa Buddy flavor, and
  a `PrintHostPrusaLinkStorage` that only lists storage.
* **Correction:** `; objects_info` (object names and outline polygons in bed
  coordinates) is in 2.9.7 too, but only in ASCII G-code; the `.bgcode` the
  Core One receives has no such line.
* **Limits:** the result is a layer-stepped envelope at toolpath
  resolution, not the designer's mesh, with no model frame (pose against the
  source STL cannot come from G-code alone). Boxes overlap; the mesh is big
  (33 MB for a 25k-triangle model).
* **Unverified:** that a real Core One serves `refs.download` while a job is
  running, on which firmware, and after how long; behaviour when printing
  from USB; whether the file remains after the print; PrusaSlicer 3.x
  output (needs a build).
* **Several objects / one model of several bodies:** not separated; one
  compound per job (`tools/printer/README.md`, Limits). Object labels in the
  G-code (`; printing object <name> id:N copy M`, or `M486`) could split
  objects when the slicer emits them; bodies inside one object have no label.
* **Next small demo:** a behavior that chains `wait_for_job_model` ->
  (start the process that consumes the model) and `wait_for_printer_ready`
  -> unload, guarded per job. Then the real printer; the checks that need it
  are in section 7. Open: the STL lives in the service container (lost on
  restart); feeding it to the pose-model training, or into the world as a
  scene object, is not built. Step 5g plans the first part of this with
  preloaded parts.

## 5g. Prepare the printed model while it prints (preloaded parts)

The printing time is long enough to get the model ready to perceive, so that
perception can start as soon as the print finishes. A model cannot be imported
fresh yet (that research is on `print-part-import`: `create_object`,
`import_part.py`), so this step uses **preloaded** parts: the targets in
`configs/rebot/targets.yaml`, parked out of reach by
`configs/rebot/test_parts.updates.pbtxt` (deploy with `--//:test_parts`).
PrusaLink's reports choose the part and the moment.

**Goal / demo.** Two phases of one job:

1. *While printing (`MODEL_READY`).* The tree picks the preloaded part that
   matches the job's file and registers it with the pose estimator. The part
   stays parked; nothing is placed on the bed.
2. *When the printer reports ready (`READY`, bed strictly below 30 C).* The
   tree puts that part on the bed, then perceives and picks it with the
   existing cycle, with no registration delay.

Demo: upload a file named for `test_benchy` to the mock printer
(`tools/mock_printer`, `curl --digest ... PUT ... Print-After-Upload`). Show the
Benchy registered and still parked while the mock prints; then, once the bed
cools below 30 C, show it on the bed and picked. Repeat with a file named for
`rebot_printed_part`.

**Pieces, smallest first:**

1. *Mapping.* An optional `prusalink_file` key per target in
   `configs/rebot/targets.yaml`, matched on `ModelStatus.file_name` without its
   extension. An unknown or missing file is an explicit failure, never the
   default part.
2. *Prepare on `MODEL_READY`.* A `wait_for_job_model` node, then a check that
   the decision is `MODEL_READY` and `model_ready` is true (not merely that the
   skill succeeded), then registration of the chosen target with the pose
   estimator, using its `pose_estimator_id` and `confidence_threshold`.
   `research/tools:configure_cell` writes this registration into `register.sh`
   today, once per deploy; here it runs per job, and is skipped when the id is
   already registered.
3. *Place on `READY`.* A `wait_for_printer_ready` node bound to the job id, then
   a check of `outcome == READY` and `ready_for_unload`, then a step that puts
   the part on the bed. It sits in a `bt.Sequence` before any `move_robot`,
   never in `bt.Parallel` (`update_world` locks the universe; executive error
   18201). It follows the existing `update_world` pattern
   (`src/hardware/robot.py`, the task that places an object on a frame;
   `src/hardware/machine.py`), with the bed centre computed as
   `research/tools/cell.py` does (`bed_centre`, using each target's `size_m` and
   `lying`), and returns the previously placed part to its parking pose, so only
   one part is ever on the bed.
4. *Perception.* The existing pick runs with the chosen target's
   `pose_estimator_id`, already registered in phase 1.
5. *Wire-up.* Behind config, so the current `omts_app` path and the `omts` and
   `lab_bb_01` cells are unchanged.

**Limits.** Preloaded parts only. The G-code STL from section 5f (a
layer-stepped envelope with no model frame) is not used to register or place;
only the file name selects the part. Simulation only; the real printer's file
naming (8.3 short `file.name`) is unverified (section 7). Needs
`--//:test_parts`. The per-job consumption guard (no repeated pick of one job)
stays the separate next demo of sections 5e and 5f.

**Design (2026-11-16).** The artifact that registration and the world share is
an **installed scene-object asset**, as in intrinsic-core: the stock
registration and the `create_object` skill both read a part from one. Per job:

1. **Import:** the mesh becomes the asset `ai.intrinsic.<name>`
   (`SceneObjectImport.ImportSceneObject`, then
   `InstalledAssets.CreateInstalledAsset`). Preloaded parts skip this; their
   asset comes with the deploy.
2. **Register** on `MODEL_READY`: the deployed `train_service`
   (`ai.intrinsic.ioc_train_service`) builds and saves a pose estimator for the
   asset. The world is not touched.
3. **Place** on `READY`: the `create_object` skill from the same asset, once a
   Spawner is available; until then the parked part is moved with `update_world`.

Stages, each ending with a registered, detectable pose estimator: (1) the host
tool on a mesh file, (2) the same with the service's STL, (3) the validated
steps as a skill. A skill reaches services as `ResolvedDependency` fields in its
parameter proto (`(intrinsic_proto.assets.field_metadata).dependency`), as
`create_object` does for `InstalledAssetsReader`.

**Stage 1: done (2026-11-16), `research/tools:prepare_part` and
`research/tools:detect_part`.** `prepare_part` imports an STL or GLB, sets the
print's physics, installs it and registers it (`part_asset.py`; import and
install from `print-part-import`'s `import_part.py`, registration through the
deployed `train_service` with `x-resource-instance-name: train_service`, the
way a skill reaches a service). `detect_part` moves to `view`, captures, runs
`estimate_pose_multi_view` with a given estimator and prints each estimate in
the world beside `--truth` objects.

```bash
bazel run //research/tools:prepare_part -- --mesh part.stl --name my_part
bazel run //research/tools:detect_part -- \
  --estimator_id ai.intrinsic.my_part_object_on_a_table --truth <bed object>
```

* **Demo:** the miniature schnauzer (10k triangles,
  `models/test_public_domain` on `print-part-import`), on the bed from earlier
  `print-part-import` runs. Import, install and registration took 0.5 s each.
  Detection: score 0.92, position within 1 mm of the world object
  (0.5660, -0.0003, 0.1916 against 0.5659, -0.0002, 0.1907), yaw within 0.3
  degrees. The probe assets were uninstalled afterwards.
* **The estimates are in the camera sensor's frame** despite the field name
  `root_t_target`; `omts_app` composes them with the sensor's pose
  (`dynamic_frame_calculator.py`), and so does `detect_part`.
* **Check what is on the bed before a detection.** The default part was parked
  and a figurine was on the bed, so the default part's estimator found nothing
  (scores 0.05 and 0.02), as it should.
* **Not done:** the Benchy. It is in the world only with a `--//:test_parts`
  deploy (or a spawn).

**Stage 3: the registration as a skill, done (2026-11-16),
`skills/perception/` (`ai.omts.register_pose_estimator`).** Stage 2 (the
service's STL on the host) is skipped for now, and detection accuracy is not
being examined.

* **A `py_skill` declares services as `ResolvedDependency` fields of its
  parameters and needs no equipment manifest and no SDK allowlist entry**, as
  intrinsic-core's `estimate_pose_multi_view` does. It builds with
  `bazel build //skills/perception:register_pose_estimator_skill` and installs
  with `inctl skill install` like the printer skills. This supersedes the
  printer skills' allowlist patch for new skills.
* **Parameters:** `installed_assets` (requires `InstalledAssetsReader`),
  `train_service` (requires `TrainService`), `scene_object` (an installed
  scene-object asset id) and `pose_estimator` (the id to create), plus optional
  prompt, thresholds, iterations and timeout. It reads the asset's scene object,
  has `train_service` build and save the estimator, deletes the job, and never
  touches the world. The skill connects with
  `intrinsic.assets.dependencies.utils.connect`, which adds the routing metadata.
* **The platform fills a dependency only when the process names its provider.**
  `train_service` is a solution resource: `solution.resources["train_service"]`.
  The runtime's `InstalledAssetsReader` is not a resource: left empty it arrives
  with no interfaces (`MissingInterfaceError`, seen in the skill pod's log). It
  works as `ResolvedDependency(name="intrinsic_runtime")`
  (`ai.intrinsic.runtime`'s instance name), which `part_asset.py` passes. A
  behavior tree node needs the same.
* **Demo:** `prepare_part --via_skill` installed the default part's mesh and
  the skill registered its estimator through the executive in 1.1 s; the asset
  appeared in `inctl asset list` and was uninstalled afterwards.
* **Tests:** `//tests/unit:test_register_pose_estimator` runs the skill against
  fake `InstalledAssetsReader` and `TrainService` servers on loopback: the
  registration, the default prompt, invalid parameters, a missing dependency
  interface, an asset that is not a scene object, a training failure and an
  existing estimator, the last two checking that the training job is deleted.
* **`train_requests.py` is shared** by the skill and `research/tools:part_asset`.
* **Not done:** a behavior tree node that chains `wait_for_job_model`, the
  mapping (`src/core/printed_targets.py`) and this skill; importing the
  service's STL as the asset (stage 2); placing the part on `READY`.
* **The cluster had no `ai.omts` printer skills or `prusalink` instance** when
  this skill was first installed: the running cell had been deployed without
  them. `//:rebot_solution` now also lists the registration skill, so a deploy
  carries it with the PrusaLink service and the printer skills.

**Piece 2: the tree that prepares the part while it prints, done (2026-11-16),
`src/behaviors/prepare_printed_part.py`, run by
`research/tools:prepare_printed_part`.** `wait_for_job_model`, then a run-time
`bt.Selector` over the targets on a CEL condition of the wait's result, one
branch per target in `targets.yaml`, each running `register_pose_estimator`
with that target's constants, and a last branch, `bt.Fail`, for a file no target
matches. The tree is static; only the branch is chosen at run time, so no
`bt.PythonScript` is needed (it could not import `src.*`).

* **Demo, on the deployed cell with the mock printer** (`tools/mock_printer`,
  files uploaded with `curl`; `--after_job_id` waits for a newer job than the last):
  1. A job `rebot_printed_part.bgcode` (a real `.bgcode`): the tree waited for
     `MODEL_READY`, matched the target and the skill registered
     `ai.intrinsic.rebot_printed_part_on_table_025` (1.2 s; the asset was
     listed).
  2. The same job again: the skill found the estimator installed and trained
     nothing (`already_registered`; 0.7 s). The skill does this so a tree can run
     every cycle; to change an estimator's settings, uninstall it first.
  3. A job `mystery_part.bgcode`: the tree failed with "No target matches the
     printed file", and registered nothing.
* **A CEL string needs its backslashes doubled** (`\.` is not a valid escape);
  the executive rejected the tree at import otherwise. `printed_targets.cel_string`
  does it, with a test. The condition is
  `<wait result>.model.file_name.matches('(?i)^(.*/)?<stem>\\.(b?gcode|gco)$')`,
  built by `printed_targets.file_pattern`, which has a test against
  `target_for_file`.
* **Do not use `bt.Branch` here.** A finished operation whose tree held a
  `bt.Branch` could not be deleted: the executive logged "POSSIBLE INCONSISTENT
  STATE ... The node ... does not exist" for the Branch's `if` condition, every
  later run failed with "Failed to delete the operation", and `executive.reset()`
  answered NOT_FOUND. Restarting the executive pod
  (`kubectl rollout restart -n app-intrinsic-app-chart deployment/executive`)
  cleared it. The same logic as a `bt.Selector` with conditional branches runs and
  deletes cleanly. Not reduced further or reported upstream.
* **Not done:** wiring this subtree into `omts_app` (see the end of piece 3), and
  the Benchy and other targets, which need `--//:test_parts` for their scene-object
  assets (the tree registers an estimator only for a target whose asset is
  installed).

**Piece 3: wait for ready, then put the part on the bed in simulation, done
(2026-11-16), `src/behaviors/wait_printed_part_ready.py`, run by
`research/tools:place_printed_part`.** A separate tree from the prepare one; both
are to be composed into `omts_app` at the end of this demo (see below).

* **What a real cell needs at `READY` is nothing.** The part is on the bed and
  perception finds it, so the tree only gates: `read_job_model` (the job and its
  file), `wait_for_printer_ready` on that job id (a CEL value,
  `cel.CelExpression(read.result.model.job_id)`, because a typed field rejects a
  plain string), then a `bt.Selector` that fails unless the wait's
  `outcome == READY && ready_for_unload`. A timed-out wait is a successful skill
  call, so the result must be tested.
* **Putting the part on the bed is a simulation stand-in, outside the tree.**
  `update_world` changes the belief world only, and Gazebo changes only by a
  reset (CLAUDE.md), so no tree node can make the part appear in the
  simulation. The runner, after the tree succeeds, maps the job's file to its
  target (`printed_targets.target_for_file`), puts that target on the bed at the
  live printer's bed top (`cell.bed_top_local()` through the printer's pose in the
  world, so a moved printer is followed; `lying` handled as in `configure_cell`),
  parks the others (`part_trial.parked`) and applies it with
  `apply_scene_updates --reset_sim`. `--no_simulate_part` only waits.
* **Demo, on the deployed cell with the mock printer (20 s print, 20 s cooling):**
  the default part parked off the bed first; a job `rebot_printed_part.bgcode`
  sent; the tree waited until the job's bed read 29.3 C (`READY`, 17.8 s into the
  wait); the stand-in put the part on the bed and reset the simulator;
  `detect_part` then found it in the camera image (score 0.9993, within 2 mm of
  the belief pose). A second job with a 5 s timeout failed with "Execution
  failed" (the Fail node, "not ready to unload in time") and the stand-in did not
  run.
* **Not done:** the real printer (the mock's temperatures and file names are
  assumed to match; section 7), parking the part again after a pick (the cell's
  own return area is used by `omts_app`), several jobs in a row, and a unit test
  of the trees (they build against a connected solution).

**Piece 4: composed into `omts_app --wait_for_print`, cluster-native, done
(2026-11-16), `src/printed_part.py`.** Behind the flag; without it nothing
changes, and the `omts` and `lab_bb_01` cells have no `printer` section. An
earlier version chose the target on the host (mapping the job's file to a target
in Python and rebuilding the cell config); this moved the choice into the tree.

* **The choice of target lives in the tree.** Phase A is one tree: the prepare
  subtree (wait for the model, then a `bt.Selector` over the targets that
  registers the matching estimator), the wait subtree on the same job (its id
  passed as a CEL value), and the create subtree. The host reads only the job's
  id from the blackboard: no file name, no mapping, no config swap.
* **Perception takes the estimator from the blackboard.** Every register branch
  writes its result under one key (`return_value_key`); the result carries a
  `PoseEstimatorId` (`pose_estimator_id`), which `estimate_pose_multi_view`
  accepts as `CelExpression("<key>.pose_estimator_id")`. Checked at run time
  (score 0.999). `VisionConfig.pose_estimator_key` turns it on.
* **The part is created from its asset, under one name.** `create_object`
  (intrinsic-core's skill; it works for the belief world on this cluster with no
  spawner) creates the target's installed scene-object asset
  (`ai.intrinsic.<target>`) as `printed_part`, on a `bed_top` frame on the printer
  (`configs/rebot/printer.updates.pbtxt`, world-aligned and following the printer),
  at half the part's height (`printed_targets.rest_pose`; `lying` handled). The
  cycle config then names that one object (`printed_targets.config_for_printed_part`:
  workpiece, scene object, estimator key). Before creating, the previous print and
  the stock part are removed if present (`update_world` `delete_object` under a
  `bt.Fallback`; `printer.clear_objects`). `rebot_solution` carries
  `create_object`.
* **Two operations, started with the platform's own options (2026-11-18).** The
  cycle is a second executive operation, run as
  `executive.run(cycle, keep_blackboard=True)` and, in simulation, also
  `start_from_world_state=EditWorldId.BELIEF`. Why two: the simulation is synced
  to the belief world by an option on starting an operation (`BELIEF` "keeps the
  execute belief world in its current state, but the simulation world state is
  first reset to match the execute world"); no tree node can do it, and
  `Simulation.reset()`, which an earlier version of the app called, is deprecated
  in favour of it. The part is created in the belief world, so the cycle is the
  operation that has to start from it. A real cell makes the same call without
  `start_from_world_state`.
* **The blackboard carries over only when asked.** Checked on the cluster with a
  probe (two trivial operations, the second reading a key the first wrote): without
  `keep_blackboard` the second failed; with `keep_blackboard=True` it read the key;
  with both options it ran in 3.7 s. So the earlier "prelude" (a subtree that read
  the job again and re-ran the registration to put the estimator back under the
  key) is gone, with `build_ensure_estimator_subtree` and the `prelude` argument of
  the cycle builder, and the host no longer reads anything from the first
  operation. The earlier note here, that the blackboard "cannot be seen" by the
  second operation, was true only by default.
* **Demo, on the deployed cell with the mock printer:** the estimator uninstalled,
  the stock part on the bed, a job `rebot_printed_part.bgcode` sent;
  `omts_app --wait_for_print --after_job_id=6 --num_cycles=1` waited 31 s for the
  print and cooling, registered the estimator (it reappeared in `inctl asset
  list`), removed the stock part, created `printed_part` on the bed, reset the
  simulation once (then through the host's `simulator.reset()`, now replaced by the
  options above), and ran the full cycle on `printed_part` with the estimator from
  the blackboard: "Execution successful" for both operations. The world then held
  `printed_part` and no `rebot_printed_part`. Rerun with the options
  (2026-11-18, the default part, job 12 after job 11): the print phase, then the
  cycle started with `keep_blackboard=True` and `start_from_world_state=BELIEF`;
  "Execution successful" for both operations, so the simulation had the part and
  the estimator came from the kept blackboard.
* **`--after_job_id` is the id before the one to wait for.** (`6` for a job 7.)
  A job at or below it is ignored; passing the job's own id waits for a job that
  never comes, and the run must be killed and its executive operation cancelled.
* **`bt.Selector` runs with an empty `bt.Sequence` as a no-op branch and
  `bt.Fallback` tolerates an absent object; `bt.Branch` must not be used** (see
  piece 2).
* **Tests:** `//tests/unit:test_printed_part` (the print phase returns the config
  and the run options: the blackboard kept, and `BELIEF` only in simulation; the
  deprecated reset is not called; a failed tree returns nothing; it needs the
  section; `main` runs the cycle for the printed part with those options, and a
  plain run is unchanged),
  `test_printed_targets`, `test_config` and `test_hardware_adapters` (the keyed
  estimator); all 32 test targets pass.
* **Not done:** the real printer; several jobs in a row (each run waits for
  one job; the part stays on the bed after the cycle); other targets' assets
  (the default part's comes with every deploy, the others with
  `--//:test_parts`, or `research/tools:prepare_part`, below); and
  `create_object` with `BELIEF_AND_SIM`, which would replace the world-state sync
  but needs a Spawner service (not on this cluster; whether a catalog asset provides one is
  unchecked). A's frames are done (piece 5).
* **Dead code:** `research/tools:place_printed_part` is the earlier stand-in (a
  `part_trial` placement and `apply_scene_updates`), still working but no longer
  what the app does.

**Piece 5: A's frames follow the printed part's height, done (2026-11-17),
`src/core/drop_off.py`, `src/behaviors/create_printed_part.py`.** A is where the
cycle sets the part down on the ground (the `place_vise`, `pre_place_vise` and
`machine_approach` frames in `configs/rebot/scene.updates.pbtxt`, 0.55 m out at
130 deg from the robot base, the tool tilted like the grasp on the bed); the
frames were fixed to the default part's 30 mm height, so a taller part was set
down too low.

* **What follows the part and what does not.** The grasp frames are computed
  from each detection, and the return placement keeps the z of the pre-grasp
  frame, so the return follows any part. The camera view and the return area's x
  do not depend on the part's height. A's frames were the one static,
  height-dependent item.
* **`drop_off_frames`** is `research/tools/a_frames.py`'s maths in plain Python,
  so the app can compute it (`src/core` has no numpy); `test_drop_off` checks it
  equals the research tool's for several heights, tilts, radii and bearings.
  Inputs: the grasp tilt (`grasp.approach_tilt_degrees`), A's radius and bearing
  (`printer.drop_radius_m`, `drop_bearing_degrees`, the committed 0.55 and 130)
  and the part's half height.
* **In the tree.** Each target's branch of the create subtree is now a sequence:
  `create_object`, then three `update_world` `update_transform`s on A's frames,
  with that target's frames as constants (the heights come from `targets.yaml` at
  build time). Belief world only; frames need no simulator reset.
* **Demo:** a job `test_benchy.bgcode`, with the Benchy installed as
  `ai.intrinsic.test_benchy` by `research/tools:prepare_part --units m` (its STL
  is in metres: the default `--units mm` shrank it a thousandfold, 0.1 mm wide).
  `omts_app --wait_for_print --after_job_id=7` registered the Benchy's estimator,
  created it, moved A's frames (`place_vise` z 0.015 to 0.024; `pre_place_vise`
  (-0.3039, 0.3621, 0.0447) and `machine_approach` z 0.1447, equal to the
  computed ones), reset the simulation, and the full cycle (pick, set down at A,
  pick, return) succeeded with "Execution successful" for both operations.
* **Limits.** Not checked offline for a taller part: the reach of A's frames
  and the clearances (`a_frames`, `cell_checks`) are the research tools' job, and
  A's closest radius is bound by a joint limit at this tilt (HANDOFF 5c). A part
  above about 40 mm may fail them, and the tree does not check. The Benchy passed
  the cycle once.

**Stage 2: the part from the job's own G-code, done on the host (2026-11-17),
`research/tools:prepare_part --job <id>`.** The PrusaLink service's STL of a job
(`GET /v1/jobs/<id>/model.stl` through the ingress; millimetres, in the printer's
bed coordinates, so the tool moves it to its own centre) goes through the same
import, install and registration as a mesh file, and `omts_app --wait_for_print`
then ran the full cycle on the part created from it.

* **Demo, job 8's part (48 x 36 x 25 mm, 64,752 triangles, 35,002 vertices, 3.2 MB):**
  imported, installed as `ai.intrinsic.job8_part`, registered through the skill,
  listed in a one-entry scratch targets file, a job `job8_part.bgcode` sent;
  the app waited for the print, created the part, reset the simulation and ran
  the cycle: "Execution successful" for both operations. Repeated with the closed
  mesh below (`job8_wrap`): the same.
* **The raw mesh works, but is not a good mesh.** It is a union of overlapping
  extrusion boxes: not closed, so the import service reports volume 0 (mass 0 g,
  unusable in the simulator; `print_mass` now falls back to 30 % of the bounding
  box's volume, printed as a warning, and 5 g is about right), and 60k triangles is
  far above the ~10k that FoundationPose handled in the earlier trials. The cycle
  passed once with it; the time and memory it costs were not measured.
* **Decimation does not help; the import service's geometry pipeline does.**
  `ImportSceneObjectConfig.geometry_operations` takes processing steps per geometry
  type (`Intrinsic_Visual`, used by the pose estimator and the renderer;
  `Intrinsic_Collision`, used by the planner and the simulator). Steps available:
  `alpha_wrap`, `convex_hull`, `coacd`, `mesh_simplification`,
  `isotropic_remeshing`, `scale` (`intrinsic/geometry/processing/pipeline_config.proto`).
  On job 8 (import time included):

  | Pipeline | Triangles | Closed | Time |
  | --- | --- | --- | --- |
  | none | 64,752 | no | 0.5 s |
  | visual `simplify` 0.3 mm, or 2 mm | 60,014 | no | 18 s |
  | visual `alpha_wrap` 2 mm | 2,832 | yes | 0.5 s |
  | visual `alpha_wrap` 1 mm | 8,524 | yes | 1.6 s |
  | visual `alpha_wrap` 0.5 mm | 29,742 | yes | 3.1 s |
  | visual `alpha_wrap` 1 mm + `simplify` 0.3 mm | 8,522 | yes | 3.6 s |
  | collision `convex_hull` | 200 | yes | 0.5 s |
  | collision `coacd`, threshold 0.05, 8 hulls | 1,966 | yes | 12 s |
  | collision `alpha_wrap` 2 mm + `simplify` 0.5 mm | 2,830 | yes | 2.1 s |

  `simplify` stalls on an open mesh (it removed 4,700 triangles at any tolerance and
  took 18 s). `alpha_wrap` is the union: it wraps the soup into one closed mesh,
  follows the shape to within its alpha, and gives the volume and centroid the
  import service could not (12.3 cm^3, so 5.2 g, against 12.97 estimated).
  `isotropic_remeshing` rejected a factor of 2 (it must be below 1).
* **Recommended for a printed part:** visual `alpha_wrap` at about 1 mm (a few
  thousand to ten thousand triangles, closed), collision `convex_hull` (cheapest,
  closed, over-approximates concavities) or `coacd` (several convex pieces, the
  safe form for a dynamic body in a physics engine, 12 s). Used for the second
  demo: `--visual alpha_wrap:1 --collision convex_hull`. Which collision form
  Gazebo's contact simulation of the grasp needs was not checked.
* **To look at them:** `bazel run //research/tools:mesh_viewer -- --job 8 --out
  <dir> --launch` imports the job's mesh with and without the steps, reads each
  mesh back from the geometry service as a GLB (the visual one for the raw mesh and
  the alpha wrap, the collision one for the convex hull), writes a Gazebo world
  with them side by side (raw, alpha wrap, convex hull, and the hull transparent
  around the wrap) and opens it in its own `gz sim`, in the partition
  `mesh_viewer`, so the cluster's simulation is untouched. The viewer loaded all
  six models and took the camera pose; the rendering itself was not seen (the
  GUI's screenshot service reported success but wrote no file, and an X grab was
  refused). The meshes came back as 3.50 MB (raw), 0.15 MB (alpha wrap, 1 mm) and
  4.7 kB (hull). `alpha_wrap` is CGAL's (`alpha_hull_3.cc`).
* **Not needed here:** a convex hull as the *visual* mesh (it would fill every
  concavity the pose estimator matches against); a local union (`manifold3d` and
  `trimesh` are not in the Python dependencies, and `fast_simplification` is not
  installed either); the import service's pipeline does it.
* **The pose estimator caches a mesh by estimator id** (section 5d): a new mesh
  for a part needs a new id, or a restart of the estimator pod. The demos used
  new names.
* **Not done, so not in its final shape:** the import still runs as a host tool
  before the app, and the part is still a hand-written entry in a targets file
  (its size, its estimator id and file name). In the final shape the service (or a
  skill) imports and installs the asset when the model is ready, and the entry is
  derived from the job: the size from the imported mesh (`visual_stats` of the
  import, or the STL's own bounds), the id from the job. The owner of that step is
  open. The mesh also carries no model frame (a G-code mesh is centred on its
  bounding box), so what the estimator reports is the box centre, not the
  designer's origin.

**Stage 2 at scale: a figurine sliced for a Core One (2026-11-17).** The
earlier stage-2 runs used the 39 KB test fixture
(`tests/unit/testdata/prusaslicer_2_9_7_part.bgcode`, a 48 x 36 x 25 mm part)
under different file names (the name only selects the target); it is not the
warrior job (that file lives in the author's `~/omts-slicer-lab/`, not on this
machine) and the Benchy demo's G-code content played no part (its asset was the
repo's Benchy mesh). The schnauzer is the first real print through this path.

* **Slicing: `research/tools:slice_part`.** PrusaSlicer 2.9.7 (a user Flatpak
  here). Its command line cannot resolve vendor presets (they `inherits` each
  other), so the tool flattens them from the vendor bundle
  (`PrusaResearch.ini`) into plain config files, then runs
  `prusa-slicer --load ... --export-gcode`. Defaults: `Prusa CORE One 0.4
  nozzle`, `0.20mm BALANCED @COREONE 0.4`, `Prusament PLA @COREONE`, binary
  G-code, as the warrior job's name says. The Flatpak sandbox needs
  `--filesystem` for the folders (the tool passes them). `test_slice_part`
  covers the inheritance (parents, `;` lists, overrides, cycles, dropped keys).
* **The job:** `models/test_public_domain/18miniature-schnauzer-figurine_10k.stl`
  (on `print-part-import`; 40 x 100 x 89 mm, 10,000 triangles, closed) sliced to a
  3.8 MB `.bgcode`, 444 layers, six times the warrior's 594 KiB. Sent to the mock
  printer as `schnauzer.bgcode`; the service built its model in about 30 s.
* **The mesh from that G-code is huge: 187 MB, 3,742,524 triangles**, 58 times
  the fixture's. By type (`by_type/<slug>.stl`, lowercase slugs):
  `external_perimeter` 1,085,652, `perimeter` 1,072,212, `solid_infill` 843,036,
  `internal_infill` 669,468, `bridge_infill` 35,940, `overhang_perimeter` 30,384,
  `top_solid_infill` 5,832. Even the visible skin is over a million triangles
  (a curved wall is thousands of 0.2 mm segments). Its bounds (39.9 x 100.0 x
  88.8 mm) match the STL's (39.9 x 100.0 x 88.9 mm).
* **The import service accepted all of it**, with no message-size problem
  (the "large jobs through the cluster" item in section 7 is partly answered:
  187 MB through the ingress and `ImportSceneObject` works; the time is the
  cost). Visual `alpha_wrap` on the 3.7M triangles:

  | Alpha | Visual triangles | Closed | Volume (STL's: 80.55 cm^3) | Import time |
  | --- | --- | --- | --- | --- |
  | 1 mm | 42,050 | yes | 82.1 cm^3 (+1.9 %) | 55 s |
  | 2 mm | 12,228 | yes | 83.7 cm^3 (+3.9 %) | 25 s |
  | 3 mm | 6,998 | yes | 85.6 cm^3 (+6.3 %) | 23 s |

  The union of 3.7 million overlapping boxes recovers the part's volume to a few
  percent, so the mass comes from the mesh and needs no fallback. Collision
  `convex_hull` of the 3.7M: 3,204 triangles, closed, 1.9 s. `coacd` was not
  run at this size. Imports are cached by content, so a repeat is instant.
* **End to end:** `prepare_part --mesh <the job's STL> --name schnauzer --visual
  alpha_wrap:2 --collision convex_hull --via_skill` installed
  `ai.intrinsic.schnauzer` (12,228 visual, 3,204 collision triangles, 35.3 g) and
  registered its estimator; a one-entry scratch targets file named it; then
  `omts_app --wait_for_print --after_job_id=10` read job 11, created
  `printed_part` from the asset, moved A's frames (`place_vise` z 0.0444, half
  the part's 88.8 mm), reset the simulation (4 s) and ran the cycle: "Execution
  successful" for both operations, the part on the bed at z 0.19. One run; the
  reach and clearance of a 100 x 40 x 89 mm part at A and in the gripper were not
  checked offline.
* **Viewer:** `mesh_viewer --mesh <the job's STL> --reference <the original STL>
  --no_raw --wrap_alpha 2 --launch` shows the designer's STL (blue), the wrap
  built from the G-code (green), the hull (orange) and the hull around the wrap.
  `--no_raw` leaves out the raw mesh, whose GLB would be hundreds of MB. Loaded
  all models; the rendering was not seen from here (no screenshot).
* **For a clean mesh `alpha_wrap` is not a reduction:** on the original 10k
  schnauzer STL, 1 mm gave 48,408 triangles and 2 mm 13,070. It is for the
  G-code's overlapping soup.

**Open items:**

* The tree is built once but the target is known only after the skill result,
  so the steps must resolve it at run time (a blackboard value or a
  `bt.PythonScript`, which may import only stdlib and `intrinsic.*`, not
  `src.*`). `omts_app` currently reads one static target from `app_config.yaml`.
* Registration is a command-line tool today (`register.sh`, about 4 s once
  built); it must become something the tree can call, or run beside it. A
  pose-estimator restart drops the cache (section 5d).
* Behavior when a new job arrives while a part is on the bed.
* Keying on `sha256` instead of the file name once real files are used.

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
2026-10-30; the full comparison is in git history at `b5b4eee`). It matters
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
* **Mock vs. a real PrusaLink (2026-11-12).** The mock now follows the OpenAPI
  spec for upload (Overwrite, 409 on a running job, folders, POST/HEAD/GET on
  files), version, info, storage and errors. Still unchecked on a real
  printer: the `refs.download` path form, the Digest realm, whether
  `FINISHED` accepts a new job before it is cleared, 8.3 short `file.name`,
  and the status/job bodies in `FINISHED` (does `job` stay present?).
* **The service pulling a job's G-code from a real printer (section 5f).** To check
  on the Core One, once, with a job running:
  * that `GET /api/v1/job` lists `file.refs.download` and the path serves the
    file (Prusa's spec gives `/api/files/local/<name>/raw`; the file `GET`
    returns metadata only), and on which firmware versions;
  * that the downloaded bytes equal what the slicer sent (compare SHA-256 with
    the exported file);
  * how soon after the job starts the file can be downloaded;
  * what happens when the job was started from USB or from the printer's
    own storage, and whether the file is still there after the print;
  * that a real `.bgcode` decodes (only slicer 2.9.7 output has been tried;
    the printer might store or serve a different encoding);
  * whether the Digest login the service already uses also covers the
    download.
* **PrusaSlicer 3.x output.** Read from source only (3.0.0-alpha14); no 3.x
  build was made or run. Slicing a model with it and running
  `gcode_to_stl` is the check, deliberately not done yet.
* **A real printer behind the cluster.** The `--//:printer_url` route (real
  Digest login, a printer on another machine) was built and unit-tested but
  never run against hardware. Neither was a password delivered as a secret
  (`password_env` has no path into the cluster; the flag writes it into the
  solution config).
* **Large jobs through the cluster.** Only a 600 KB job was pulled; the service
  limit is 256 MiB and the STL is about 55 times the G-code size.
* **Several objects, or one model made of several bodies (section 5f).** The
  tools do not separate them: one compound for the whole job.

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
* **Slicer lab (outside the repo):** `~/omts-slicer-lab/` on the author's
  machine holds a Docker build of PrusaSlicer 2.9.7 (`ps297/`), a browser GUI
  (`gui.sh`, then http://localhost:6080/vnc.html), a CLI wrapper (`run.sh`),
  and the sample jobs used for section 5f (`out/`, `toolpaths/`). Not tracked;
  rebuild from the `version_2.9.7` tag if needed. Test fixtures derived from it
  are in `tests/unit/testdata/prusaslicer_2_9_7_part.{gcode,bgcode}`. The
  slicer-hook leftovers there (`caps*`, `hook_out`, `hook.sh`,
  `inspect_capture.py`, logs) were deleted on 2026-11-13.
