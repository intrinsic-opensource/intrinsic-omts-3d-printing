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
    success, and restarting the service does not help. Use a new id when changing
    a prompt, a threshold or a mesh, or clear the old one first (step 4h,
    2026-11-12: `import_part --register` does, with an uninstall and a cache
    eviction). Whether a deploy removes the registration is not settled: there it
    did not.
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

### Step 4h: Load an STL into the running cell (2026-11-12)

> **Branch `print-part-create-object` (cut from `rebot-grasp-target`) assumes
> the `create_object` skill works, i.e. that a spawner service
> (`ai.intrinsic.spawner`) exists.** `import_part` here has no custom spawn: it
> imports, fixes the physics, installs the asset (always: the skill reads it)
> and creates the part with the skill (`BELIEF_AND_SIM`), and `rebot_solution`
> declares the skill. The pod-IP spawn into Gazebo and its flags (`--no_spawn`,
> `--install`) exist only on branch `print-part-import`, where everything below
> was run; the bullets about them are kept as findings, not as this branch's
> behaviour. **Untested on this branch:** the skill path has not been run from
> `import_part` (an earlier probe ran the skill with the same parameters, without a
> spawner, and it created the belief object only), and with no spawner in
> `@intrinsic-core` the simulation half cannot work yet. Kept from that work:
> quadric decimation (`--decimate`, `decimate_stl`), the figurines in
> `models/test_public_domain`, parking (`--park`, `--parked`), the PLA sphere
> physics, and registration with `clear_registration`.

**Status: done in simulation, apart from the items under "Not tried".** Any STL
becomes the part on the printer's bed while the solution runs, with no rebuild
or redeploy. Demo: the low-poly 3DBenchy, imported and registered at run time,
then found, picked, set down at A, picked again and returned (59 s, estimator
score 0.9964). How to run it, with `research/tools:import_part`:

```bash
bazel run //research/tools:import_part -- --stl part.stl --name my_part \
  --register --out /tmp/my_part
bazel run //src:omts_app -- --address=localhost:17080 \
  --config=/tmp/my_part/app_config.yaml --num_cycles=1
```

What it does, and what was learned:

* **Import.** The tool converts the mesh to metres (`--units mm|m`: an STL has
  no units) and moves its origin to the bounding box's centre, because the pose
  estimator's registration ignores a visual pose. It sends it to
  `SceneObjectImport.ImportSceneObject`, which the ingress routes from
  `localhost:17080` with no API key. The operation has to be polled with
  `GetOperation`: the service answers `WaitOperation` with UNIMPLEMENTED. It took
  0.0 to 0.5 s for 900 to 2200 triangles.
* **The import's physics is a placeholder:** 5742 kg/m^3 (88.5 g for the
  Benchy), the centre of mass at the origin and an identity inertia matrix
  (1 kg m^2). The tool replaces it with a deliberate approximation, because the
  simulation needs no more. The mass is the volume the import service reports,
  times PLA's density (1240 kg/m^3), times 0.34, the effective solid fraction of a
  typical print (shells and sparse infill; the in-repo printed part is 20 g in
  48 cm^3, which is 34 % of solid PLA), so about 420 kg/m^3. The centre of mass is
  the service's volumetric centroid. The inertia is that of a solid sphere with the
  same volume and mass, 0.4 m r^2 on every axis. `--density`, `--fill` or
  `--mass_g` override it. For the Benchy the sphere's inertia (6.2e-7 kg m^2) is
  1.7 to 3.2 times smaller than the integrated one (1.06e-6 to 1.95e-6), and a
  long part would be further off; an earlier version integrated the mesh exactly
  (Eberly's polyhedron method, checked against a sphere, a cylinder and a regular
  hexagonal prism) and was dropped for simplicity (commits `695bbe2` and
  `c991875`). The mesh must be closed; the tool warns when the service says it is
  not, since its volume is then unreliable.
  Checked in Gazebo's generated world SDF (`/world/default/generate_world_sdf`):
  the live-spawned parts hold the values the tool writes (a prism: 15.97 g and
  2.773e-6 kg m^2 on all axes, standing upright on the bed), and the world has no
  `auto_inertia` tags, so the simulator's `--enable_auto_inertial` did not replace
  them. Not corrected: friction, torsional friction and contact stiffness stay at
  the import's defaults (mu 1, torsional 1, kp 1e12, kd 1), and `set_physics` gives
  the same mass and inertia to every link that has physics, which is only right for
  a single-link import such as an STL.
* **World.** `world.create_object` with the returned scene object, inline and
  with no installed asset, puts the part on the bed in the belief world.
  `--at X Y` offsets it from the bed's centre. `--park` moves other objects, in
  the belief world only, to the first free slot of a row at x = -0.85 (y from
  -0.6 in steps of 0.2, z = 0.05). It used to pick the slot from the argument's
  index (y = -0.75 + 0.25 i, z = 0.015), so parts parked by different runs shared
  a slot: on 2026-11-12 the Benchy and `imported_snail20k` clipped each other, and
  the Pomeranian was found at z = -14366 in Gazebo (ejected; the cause, probably
  overlap at the reset, was not confirmed). Fixed in `5f7d7f0`. A part's origin is
  its bounding box centre, so a part rests at half its height (0.048 for 92 mm);
  at z = 0.05 shorter ones drop 2 to 3 cm at a reset. The tool cannot know a
  parked part's height (the world API has no bounding box), so exact heights
  would need the asset's size or Gazebo.
* **Install as an asset (always on this branch; `--install` on `print-part-import`).**
  Intrinsic's standard second step, a gRPC
  call with no Bazel and no deploy: `InstalledAssets.CreateInstalledAsset` with a
  `ProcessedSceneObjectManifest` carrying the scene object with its corrected
  physics, as `ai.intrinsic.<name>` (the id the app config's `scene_object_id`
  already uses). 0.5 s. The platform gives it a content-hashed version
  (`0.0.1+<hash>`). The policy is `UPDATE_UNUSED`, so importing the same name
  again replaces the asset while no instance uses it (checked: a re-import at
  30 g gave the asset the new mass and inertia); `ADD_NEW_ONLY` would reject
  that. Intrinsic's own `register_using_ioc_train_service` then works on it
  unchanged (`ai.intrinsic.installed_hex` registered in 4 s, with no copied
  code). Reading an installed asset back needs `view=ASSET_VIEW_TYPE_FULL`;
  without it the response is empty. Limits: installing creates no world object
  (`inctl asset instance` can only `get` and `list`); a deploy uninstalls assets
  the solution does not declare (rechecked 2026-11-12: all four of ours were gone
  after a redeploy);
  and `import_part --register` still uses `register_scene_object.py`, because the
  tool cannot run the stock py_binary from inside a `bazel run`.
* **Registration without an installed asset.** `register_scene_object.py` builds
  the training job from the scene object proto. It is the flow of intrinsic-core's
  `register_using_ioc_train_service`, a py_binary that cannot be imported, minus
  reading the scene object from an installed asset. It takes under a second, and
  the old limits hold: a new id to change settings, gone at the next deploy.
* **Perception limits seen.** The generic prompt at 0.25 found the Benchy but
  not a 40 mm sphere (best SAM 3 score 0.0877), so the sphere was not picked.
  A cylinder and a hexagonal prism were imported only.
* **`--reset_sim` rebuilds Gazebo's world, and a connected viewer goes stale.**
  A viewer left connected across resets drew stale entities (the arm in pieces,
  the stock box on the bed, the printer misplaced) while the server's poses were
  correct; a freshly opened viewer was correct. Three resets (a bare one, a
  replace, a fresh part) crashed neither the server pod nor two viewers
  (processes alive, no crash markers), so what was reported as a crash was
  probably this stale drawing. Not confirmed. Reload the viewer after every reset.
* **A live spawn avoids the reset.** Gazebo's own `xfa.simulation.SpawnerService`
  (the plugin `SpawnerManager`, port 12395 in the simulator's pod) takes an inline
  scene object, a name, a parent and a pose, and adds the object to Gazebo and to
  `sim_world`. The ingress does not expose it: the simulator's manifest exposes
  `SimulatorControlService` and `GazeboService` only, and the public
  `intrinsic_proto.simulation.Spawner` answered UNIMPLEMENTED. The host reaches
  the pod's IP, as the `gz` tools do, so `import_part` calls it there. A
  hexagonal prism then stood on the bed with no world rebuild (rebuilds 7 before
  and after, pod restarts unchanged, both from the server's log and poses). A
  visual check of it appearing in a viewer is pending.
  * **Add-only.** A name already in the simulation fails. No remove or move API
    was found, so replacing a part or clearing the bed still needs a reset.
  * It is an internal API reached by pod IP: local simulation only, and not a
    supported interface.

* **The full stack on a redeployed solution (2026-11-12).** After a redeploy
  without `--//:test_parts`, the import tool took 3 s for import, physics,
  install, create, live spawn and registration; perception found the part and the
  cycle passed. Run on the low-poly Benchy (FoundationPose score 0.9963, cycle
  59 s) and on a generated hexagonal prism (36 x 31.2 x 45 mm, 24 triangles, in no
  library: SAM 3 scored it 0.976 with presence 1.0, where the sphere scored 0.088;
  FoundationPose 0.9985; cycle 58 s; the jaws closed across the flats, azimuth 89
  degrees and a 34.1 mm gap at the lift, and the part came back upright). One run
  each. The prism's 60 degree symmetry did not turn the grasp this time, but it
  could. The solution was unaware of the Benchy: the build graph with the deploy's
  flags has no test part (with `--//:test_parts` it has `//models/test_benchy`),
  the installed assets and Gazebo's models held none, and the mesh file imported
  (`obj_1_3DBenchy.stl`) is not packaged by any scene object. That checks the
  cluster, not the shape: the Benchy is one perception already finds.
  * **A deploy removes runtime assets but not the world, and may keep the
    estimator's registrations.** All four of our installed assets were gone;
    after a second redeploy (unchanged services) the estimator pod's
    `/tmp/cad_models` still held the meshes registered before it (listed with
    `kubectl exec`), and a registration under an old id kept its old mesh (below).
    The imported parts stayed in the
    belief world and in Gazebo, and the stock part stayed parked.
    `inctl world reset` resets the belief world to the initial one and restarts the
    simulation from it (1 s).
  * **Clearing the bed still costs one simulation reset.** The initial world has
    the stock part on the bed, and a live spawn cannot remove it (nor a part from an
    earlier import). Park it, then `apply_scene_updates --files <park file>
    --reset_sim`; imports after that are live, and the viewer needs reloading
    after the reset.

* **A large public-domain mesh: the snail (2026-11-12).** `models/test_public_domain/`
  holds four STLs of 500,000 triangles each (about 100 MB; no licence or README,
  so not committed). Run on `19snail.stl` (37.8 x 99.4 x 74.5 mm, 149.27 cm^3, so
  62.9 g by the PLA defaults). All numbers are from runs on the local cluster, one
  run each.
  * **The import takes 500k triangles.** SAM 3 found it (score 0.8837), but
    FoundationPose ran out of GPU memory loading the mesh (`cudaMalloc: out of
    memory`, RTX 4090 Laptop, 16 GB). With the 225k-triangle Benchy that makes two
    failures; 24 to 900 triangles, and now 20k, load. Registration succeeds even
    for a mesh FoundationPose cannot load, so the failure shows only at the first
    estimate.
  * **`--resolution coarse|fine` changes nothing for an STL** (the proto documents
    it for non-mesh geometry only; the triangle count stayed 500k). The flag was
    removed (it was never effective); not tried on CAD input.
  * **The import service's mesh simplification barely reduces it.** With
    `--simplify 2` (a `mesh_simplification` step, 2 mm Hausdorff distance, on the
    visual and collision geometry) the result had 487,116 triangles, 3 % fewer,
    after 530 s. 0.2 mm and 0.5 mm exceeded the 300 s wait (no result). The
    service runs in the `geomservice` pod on about one core, and it kept working on
    abandoned requests after the client stopped. Why the reduction is so small is
    **not established** (possible: the service's 2-minute default timeout returning
    a partial result, or a different meaning of the distance; neither checked).
    The `--simplify` flag was removed as ineffective, with its 900 s wait.
  * **Local decimation works: `--decimate N` and `decimate_stl`.** Two attempts,
    the second kept.
    * *Vertex clustering (numpy, no dependency), dropped.* 500,000 to about 10k to
      20k triangles in 11 s, but the result is not manifold: on the 10k snail,
      859 edges were shared by 4 to 10 triangles and 354 triangles were duplicates
      (no boundary edges, so no holes; counted after merging coincident vertices).
      The service reported it "not closed" and its volume as 0, so `import_part`
      took the volume and centroid from the original mesh. Dropping the duplicate
      triangles cut the bad edges to 26 and the service still said "not closed";
      40 random grid offsets and cell sizes from 2.16 to 2.27 mm gave 10 to 26 bad
      edges at best, never 0. That cleanup was reverted.
    * *Quadric edge collapse (`fast-simplification` 0.2.0, kept).* The same snail
      to exactly 10,000 triangles in 0.4 s, every edge shared by exactly 2
      triangles, no duplicates; the service calls it closed and gives 149.16 cm^3
      against 149.27 for the original (0.07 % less). All four figurines: closed,
      volumes within 0.2 % of the originals (snail 149.16, Pomeranian 218.48,
      Shih-tzu 98.07, schnauzer 80.55 cm^3 at 10k). It is not one of the solution's
      Python dependencies: it is installed separately, as `prompt_sweep`'s
      onnxruntime is (`research/tools/README.md`), so this is a custom path
      behind the flag, taken because no Intrinsic mechanism reduced the mesh. Two
      traps: welding the STL's repeated vertices with rounding to 1 um (in metres)
      merged distinct vertices and left the schnauzer open, so the weld is exact;
      and the decimation is not scale independent (the schnauzer came out open in
      metres and closed in mm), so `import_part` decimates in the file's own units
      before converting. The detail lost was not measured. A full cycle on the
      quadric-decimated schnauzer passed (59 s, jaws 37.5 mm, lifted to z = 0.244,
      back upright); the other three were checked for closedness only, with the
      earlier runs below using clustered meshes.
  * **Graspability.** The jaws close along world y, so the snail's 100 mm length
    must lie along x: `--yaw` (new) turns the part about z when placing it. Run
    with yaw -90 (`--yaw 90` was set up first and replaced before its cycle, so it
    is untested): the cycle passed in about 57 s, and the snail was back on the bed
    upright afterwards, heading about -93 degrees. Not recorded: the
    FoundationPose score and the jaw gap (the pose recording was empty because the
    `GZ_*` settings above were missing), so only the end state is known.
  * **Three more figurines, 10k triangles each (2026-11-12).** `--decimate 10000`
    (10,084 to 10,026 triangles, clustered meshes, see above), `--yaw -90` (their 100 mm length lies along x,
    so the jaws close across the 38 to 64 mm width), one full cycle each, all
    passed (`omts_app`: "Execution successful"; 58 to 59 s). Measured from the
    Gazebo pose recording (`/world/default/pose/info`), not from perception
    scores, which were not recorded:

    | Figurine (STL, mm) | Triangles | Mass (PLA defaults) | Jaws on the part | Back on the bed |
    | --- | --- | --- | --- | --- |
    | Pomeranian, 63.3 x 99.8 x 92.1 | 10,084 | 92.2 g | 67.0 mm | yaw -90.0, tilt 0.0 |
    | Shih-tzu, 52.4 x 99.6 x 72.1 | 10,058 | 41.4 g | 56.0 mm | yaw -93.7, tilt 0.0 |
    | Miniature schnauzer, 38.5 x 98.9 x 88.1 | 10,026 | 34.0 g | 37.2 mm | yaw -87.2, tilt 0.0 |

    Each was lifted (z up to 0.243 to 0.245), carried to A, released, grasped again
    and returned upright. The yaw drifts up to 4 degrees. The 20k snail (above)
    also passed, so no figurine has failed; whether 10k is enough detail for a
    harder part, and what happens with the part's head or legs in the jaws, was
    not examined. Each figurine needed its own estimator id
    (`ai.intrinsic.imported_<name>_object_on_a_table`).
  * **The quadric-decimated figurines, a full cycle each (2026-11-12).** After a
    redeploy and `inctl world reset`, the four were imported with `--parked`
    (live spawn, no reset), then each moved onto the bed with a reset. All four
    passed (58 to 61 s, "Execution successful"): schnauzer 37.5 mm jaws (earlier
    section), snail 40.2 mm, Pomeranian 67.0 mm, Shih-tzu 56.1 mm, measured as the
    median finger gap while the part was lifted (a 0.3 to 0.9 mm spread), from the
    Gazebo pose recording; no FoundationPose scores. Each ended upright on the bed
    (heading -94.7, -81.4, -85.1 degrees from the -90 it started at; the
    Pomeranian ended 29 mm off in y). One run each.
    * **A stale registration made the first attempt misleading.** The first
      cycles used the ids from the clustered-mesh runs
      (`imported_<name>_object_on_a_table`), which the estimator pod still held
      from before the redeploy: the snail's was the 500,000-triangle mesh
      (24 MB ply), so the first estimate failed with `cudaMalloc: out of memory`
      in 11 to 16 s, twice; the Pomeranian and Shih-tzu "passed" on their old
      clustered meshes (480 KB plys), which was not what was meant to be tested.
      Re-registered under `..._q_object_on_a_table` (490 KB plys, 10k triangles),
      the three passed. Registering again under an existing id reports success and
      keeps the old mesh (as the 4c-2 note says); here it also survived a deploy.
      Lesson: list `/tmp/cad_models` in the pod to see which mesh an id really
      holds, and do not re-register over an id without clearing it (next bullet).
    * **`import_part --register` now clears an existing id first, so a part can
      be updated under the same id.** The registration is two things: the
      installed data asset the training job saves (uninstall it with
      `InstalledAssets.DeleteInstalledAsset`, or `inctl asset uninstall <id>`) and
      the estimator service's in-memory copy of the mesh and settings by id, which
      `PoseEstimationService.DeletePoseEstimation(asset_id)` drops (it also
      deletes the file in `/tmp/cad_models`; the models stay loaded). Called
      through the ingress with the header `x-resource-instance-name:
      nvidia_pose_estimator_service`. Evicting alone is not enough, since the
      cache reloads from the asset that is still installed. `register_scene_object.
      clear_registration` does both (get the asset, uninstall it if present, then
      evict) and `register` calls it before training. Tested 2026-11-12: the snail
      registered under `ai.intrinsic.imported_snail_q_object_on_a_table` with 10k
      triangles (490 KB ply), then again under the same id with 5k (the tool
      printed "replaced the registration"); after one cycle the pod's ply for that
      id was 245 KB, and the cycle passed (57 s). Evicting the stale 500k snail's
      id by hand removed its 24 MB ply, and uninstalling its asset removed it from
      `inctl asset list`. Not tested: an id registered by the stock
      `register_using_ioc_train_service` (the same assets, so it should work), or
      a registration in use during a running estimate.
  * **Cell state left behind.** The snail, Pomeranian, schnauzer (and the older
    500k/20k snails, hex prism, Benchy) are parked in the row at x = -0.85, the
    stock `rebot_printed_part` at y = 0.2, and the Shih-tzu is on the bed, all at
    resting heights. Assets and estimators for each are installed, and so is the
    `create_object` skill. Files are in `~/omts-tools/print_part_import/<name>/`
    and `parked/` (scripts `run_cycles.sh`, `summarise.py`).

**The standard way (Intrinsic's own), and how it differs.** Import as above,
install the result as an asset (`InstalledAssets.CreateInstalledAsset` with a
`ProcessedSceneObjectManifest`: a gRPC call with no Bazel and no deploy, in
`.agents/skills/intrinsic-hardware-assets/references/runtime-scene-object-import.md`,
from Intrinsic's `sdk-examples` notebooks 011 and 003), then create objects during
a process with the `create_object` skill (`ai.intrinsic.create_object`). Its
parameters, from its proto in intrinsic-core: `object_to_create` (an installed
scene object asset), `poses`, `create_at_frame`, `attach_to_create_at_frame`,
`object_names` or `object_naming_schema`, `randomization`, and `create_in_world`
(`BELIEF`, the default, `SIM` or `BELIEF_AND_SIM`). With `BELIEF_AND_SIM` it
creates the belief object, then calls `intrinsic_proto.simulation.Spawner/SpawnObject`,
which is what `import_part` does by hand. The skill's manifest says it requires an
`ai.intrinsic.spawner` service; Flowstate's documentation (search summaries only:
its pages are JavaScript-rendered and could not be read) calls it the "Basic
Object Spawner", added with no configuration.

* `rebot_solution` has neither the skill nor a spawner. `omts_solution` has the
  skill. No solution here declares a spawner.
* **Run 2026-11-12:** the skill, built from `@intrinsic-core` and installed on the
  running `rebot_solution` cluster with `inctl asset install <bundle.tar>
  --address localhost:17080` (a deploy removes it), creating the installed
  `imported_snail20k` through a behavior tree. With `create_in_world`
  `BELIEF_AND_SIM` the object was in the belief world and not in Gazebo; with
  `SIM` it was in neither; both runs reported "Execution successful". One run
  each. The code logs "No spawner dependency provided, skipping create in sim"
  (read in `create_object.cc`; the log line was not captured). The cluster had no
  spawner.
* The spawner is not in intrinsic-core's source (only its proto and Gazebo's
  `SpawnerComponent` plugin), so it is probably a catalog asset. Whether a local
  cluster can install it is **unverified**; `inctl asset list_released` needs an
  org and catalog access.
* The standard route would make creation a behavior tree node and use public
  APIs, so prefer it if the spawner asset is obtainable. The pod-IP spawn is a
  stopgap.
* **How mature the `intrinsic_proto.simulation.Spawner` interface is (checked
  2026-11-12).** Read in source: no experimental or beta marker; two deprecated
  fields with their replacements named in the comments, and three generations of
  field numbers (1 to 3, then 4 to 6, then 7 to 9); an unversioned package
  (`intrinsic_proto.simulation`, where the scene object API is `.v1`); the only
  caller in source is the `create_object` skill; no implementation in source,
  only Gazebo's internal `xfa.simulation.SpawnerService` (plain insecure gRPC on a
  pod port, absent from the simulator manifest's exposed services), which the
  public service presumably forwards to (inferred). From search summaries of
  Flowstate's documentation: a documented catalog service, the "Basic Object
  Spawner", used through `create_object`, and the 1.29 release notes (2026-03-30)
  list a breaking change in how spawned objects are named ("Requires update to
  CreateObject skill and Spawner service"), so it existed by then. Not
  established: its first release date and its asset versions. intrinsic-core's
  history starts 2026-09-20 and the proto's only commit is that initial export, so
  it says nothing about the age. Tried and failed: fetching the Flowstate spawn
  guide, `create_object` catalog page, release notes, update policy and the
  `intrinsic_proto.simulation` gRPC reference all returned an empty page (the site
  is rendered by JavaScript), so none of that was read directly. Verdict: not a
  throwaway prototype, but not a versioned, stable API either. Use it through the
  skill and track the asset's version; the pod-IP call to Gazebo's internal
  service is the unsupported part.

Not tried: creating a world object from the installed asset (`inctl service add`,
which needs a world reset to show; and `create_object`, which needs the spawner);
a cycle at yaw +90 (the figurines all used -90); a figurine at less than 10k
triangles; the import's `resolution` option on CAD input; open meshes.

Next: check the catalog for the spawner with org access (its version history and
first release date, and the release notes read in a browser); if it installs, run
`create_object` with `BELIEF_AND_SIM` from the tool or the tree, using the
installed asset.

### Step 4i: Pick and place in the same position, and a rotation through parts (2026-11-12)

**Status: done in simulation for four parts, two rounds (8 cycles).** Branch
`print-part-create-object`.

* **Pick and place in place (`cycle.place_in_place: true`, now the default in
  `configs/rebot/app_config.yaml`).** A is B: the cycle is the pick subtree then
  the return subtree, with the return placing at the pick pose (its random
  placement shift is skipped; the transit through `view` before the place was
  skipped in the first version and is back, see below), and no load,
  machining or unload subtree and no journey to the drop-off behind the robot. A
  cycle took about 30 s without the transit (it was about 55 s); with the
  transit back, 8 cycles took 336 s in total (about 42 s each, including the
  world swap and the simulation reset between parts). Run on the snail (one run): it was
  lifted 16 mm, moved 6 cm in x on the retract along the tilted approach, and
  ended 5.6 mm off in x and 3 mm in y of where it started, the same heading
  (-94.57 against -94.56 degrees) and height. So the placement is within about
  6 mm, not exact; the part settles between the closing jaws. Measured from the
  Gazebo pose recording. Unit tests: `test_behaviors` (the tree, and a machine
  is rejected) pass. `place_in_place` cannot be combined with a `machine`.
* **Transit through `view` restored (same day, on request).** The place
  goes through `view` (`frames.transit_frame`) before descending to the pick
  pose, as the old return did; only the random shift is skipped. Unit-tested
  (`test_behaviors` asserts the transit step) and run: see the two-round run
  below. In the Gazebo recording the part is carried out to x = 0.30 (the
  `view` pose) and back, and it is held for about 650 frames per part instead of
  about 96 before, which is the transit.
* **The gripper is closed at the end of each in-place cycle (same day, on
  request).** The place releases the part, which leaves the fingers open (the
  recordings show 100 mm at the end of a cycle), and only a world reset closed
  them, in the rotation's swap. The in-place return now ends with a close at
  `view`, after the blended retract. Only for `place_in_place` (the other cells'
  cycles are unchanged). Unit-tested (the close is the last step, after the
  release); not run on the cluster.
* **Rotation through parts (`parts:` in the config).** Each entry:
  `workpiece_id`, `scene_object_id`, `pose_estimator_id`, `bed_pose` and
  `parked_pose` (`[x, y, z, yaw_degrees]`). `omts_app` takes each part in turn,
  one cycle each, `cycle.num_cycles` (or `--num_cycles`) times round (`<= 0` for
  ever). Why not all on the bed: each figurine is 100 mm long (its long axis must
  lie along x, since the jaws close along y), and the gripper's sideways travel is
  limited by the printer's towers (the return shift was held to +-2 cm in y), so
  four do not fit (reasoned from those limits and not tried). So the parts take
  turns: before each part's cycle it is put on the bed and every other part is
  parked in the belief world (`solution.world.update_transform`), and the run
  starts with `start_from_world_state=EditWorldId.BELIEF`, Intrinsic's mechanism
  for this (`.agents/skills/intrinsic-core-debugging/references/world-and-
  kinematics.md`): it keeps the belief world and resets the simulation to match
  it. This is one `executive.run` per part and round, which departs from OMTS's
  one tree per run (noted in `CLAUDE.md`). `import_part --out` writes each
  part's entry as `part.yaml`; its A-frame update was removed, since A is B.
* **Run (2026-11-12, one run each):** the four figurines registered under their
  `_q` ids (snail, Pomeranian, Shih-tzu, schnauzer), `--num_cycles=1`: all four
  cycles passed in 150 s ("Execution successful" four times), including the
  simulation following each swap. From the Gazebo recording of a second run, each
  part was picked by its own cycle (the finger gap while lifted: snail 40.6 mm,
  Pomeranian 67.2 mm, Shih-tzu 56.3 mm, schnauzer 37.5 mm, so the estimator
  found the right part each time, with the others out of view), stayed within
  x 0.50 to 0.57 and y within 3 mm, and was lifted about 2 cm.
* **Two rounds, with the transit (2026-11-12, one run):** `--num_cycles=2`
  through the four parts: all 8 cycles passed (336 s, "Execution successful"
  eight times) and the simulator did not restart (its restart count stayed at
  12). Per part, from the Gazebo recording: finger gap while lifted 40.6 mm
  (snail), 67.1 mm (Pomeranian), 56.3 mm (Shih-tzu), 37.6 mm (schnauzer); lifted
  to z 0.239 to 0.242; y within 3 cm over the whole transit.
* **A simulator crash broke an earlier two-round run (before the transit change).**
  After round 1 (four cycles passed) the simulation failed to reset
  (`UNAVAILABLE ... Failed to reset simulation`) and the `rs-gazebo-simulator-0`
  pod's restart count went from 11 to 12, at the eighth reset in a row (seven
  had worked). Not investigated. The next two-round run (above) completed all
  eight resets, so it is intermittent, and a long rotation still risks it: each
  swap costs a simulation reset.
* **Not done / open:** a part that is picked and placed with a real offset
  (a few mm) is re-placed exactly by the next swap, so a round does not
  accumulate drift; whether the rotation works on hardware is unknown (the swap
  is a simulation device). A rotation could also take the parts from fixed
  places in a larger work area with no swap, if the cell had one.

---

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
