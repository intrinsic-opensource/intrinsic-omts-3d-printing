# The real arm's perception pick as one behavior tree on the cluster

Plan (2026-12-21) to replace step 7e's hand-run pick ([`REAL_ARM.md` section 5](REAL_ARM.md#5-perception))
with a pick that runs on the cluster. In 7e the D415 estimated the 40 mm cube,
a grasp was planned, and the reBot picked, lifted and set the cube down. Each
step was a host tool, started by hand, while an agent watched the arm, the
jaws and the pods. This plan is how to do 7f ("the real cycle with
perception") so that the host submits one tree and the cluster runs all of it.
It follows `CLAUDE.md`'s spiral: each step ends in a demo on the arm.

## 1. How the pick was done (7e, 2026-12-16 to 12-18)

| Step | Tool (host) | What it ran on the cluster | What the host or the agent did besides |
| --- | --- | --- | --- |
| Register the estimator | `research/tools:register_box --text_prompt "black cube"` | `ai.omts.register_pose_estimator`, one-node tree | Re-ran it after every redeploy (registrations are lost) |
| Move to the view | `tools/jogging:move_to_frame view` | `move_robot` | Checked the output for "[✓]": the tool exits 0 when a move fails |
| Estimate | `research/tools:estimate_box --camera realsense_camera` | `capture_images` + `estimate_pose_multi_view` with `update_object_pose` | Composed the camera-frame estimate with the camera's pose and wrote the cube's pose in `root` back to the world (the skill writes it as if it were in `root`; `815a74d`) |
| Plan the grasp | `research/tools:grasp_hover --tilt 55 --approach_offset 0.06` | `ai.omts.plan_cuboid_grasp` (`camera_name: root`) | Wrote the hover frame; checked IK and limit margins with `kin.py`; judged reach and shoulder load from the offline numbers (8 N·m holds indefinitely, about 500 mm reach) |
| Open, approach, close, lift, set down, open, retreat, home | `tools/gripper:control_gripper`, `move_to_frame`, `move_to_joint` | `ai.omts.open_icon_jaws`, `move_gripper_joints`, `move_robot` | Waited 5 s after each jaw command and read the fingers (`sync_joints_from_icon` without `--write`): the jaw skills report done before the jaws arrive. Parked the cube's world object under the table, because `move_to_frame` has no collision exclusions. Lifted right after the close, and did not hold stretched poses. Went home through `view`, because home from the pre-grasp failed to plan. |
| Watch | `kubectl`, logs, `chain_cli` | | Spotted joint2 overload trips (0x10, 0x14000, 0x12), the estimator hanging (deleted its pod), code-execution pod restarts ("Solution not ready"), the ICON pod stuck on the old module after a redeploy |
| Recover | `inctl icon clear-faults` x2, `enable`, `sync_joints_from_icon --write` | | Done by hand, with someone at the E-stop |

## 2. What already runs on the cluster

`omts_app` with `vision.infeed_mode: perception` builds this pick as one tree
(`src/behaviors/pick.py`, `src/hardware/vision.py`):

* `vision.registration` registers the estimator once, before the cycles
  (`ai.omts.register_pose_estimator`).
* Move to `view`, capture, estimate, then `ai.omts.plan_cuboid_grasp`
  (`vision.frame_calculator: skill`) with `camera_name` set to the camera.
  The skill composes the camera-frame estimate with the camera's pose, which
  is what `estimate_box` does on the host. It also moves the workpiece and
  writes `pre_grasp` and `grasp`. The three steps are inside a `bt.Retry` (3
  tries, 1 s apart).
* Open (`ai.omts.open_icon_jaws`), pre-grasp, LINEAR in, close, attach, LINEAR
  out. Collision exclusions cover only gripper↔part and support↔part, so the
  cube no longer has to be parked under the table.
* With `transit_frame: view`, moves between the bed and A pass through `view`,
  the route that worked in 7e. With `stop_after: load` the cycle ends after the
  release at A.
* The sim cell runs all of this today, on the Orbbec.

So most of the work is configuration, plus the checks the agent made by eye
moved into skills.

## 3. Gaps, from what went wrong by hand

| # | Gap | Seen in 7e | Fix in the tree |
| --- | --- | --- | --- |
| G1 | `app_config_real.yaml` is `known_pose`, the Orbbec, the printed part, tilt 75 | | Config (step 1) |
| G2 | An estimate of the wrong object, or one the arm can't hold, is accepted | From home the estimator chose a print inside the printer, 813 mm out. Grasps past ~500 mm trip joint2. | `plan_cuboid_grasp` rejects a target outside a workspace box and a reach limit, so the `Retry` re-estimates (step 2) |
| G3 | Jaw skills report done before the jaws arrive; nothing checks the part is held | Open "failed" at 40.7 mm and reached 70.2 a moment later | The jaw skills wait until the sensed width settles; a grasp check reads the width (step 3) |
| G4 | No way out after a failure in the pick | Home from the pre-grasp failed to plan; manual retreats | A `Fallback`: open, out along the approach, `view`, home (step 4) |
| G5 | The belief world's joints can be stale at the start of a run | After faults and hand moves: `sync_joints_from_icon --write` by hand | A joint-sync skill as the tree's first node (step 4) |
| G6 | The estimator can hang | Request stopped after "Extracted depth map" | A timeout on the estimate, so the `Retry` applies; deleting the pod stays manual (step 5) |
| G7 | `bt.PythonScript` runs in the code-execution pod, which restarted twice during the runs | "Solution not ready" | Keep `frame_calculator: skill`; check that no `PythonScript` nodes are left in the real tree (step 1) |
| G8 | The tree is still submitted and watched from the host | | A process asset installed on the cluster (step 6) |

## 4. Steps

### Step 1: 7f as config, the existing tree on the real arm

A new config, `configs/rebot/app_config_real_perception.yaml`, next to
`app_config_real.yaml`, which keeps `known_pose` for step 6d:

* `vision`: `camera_name: realsense_camera`, `sensor_ids: [1, 2]`,
  `infeed_mode: perception`, `frame_calculator: skill`, the 40 mm cube's
  scene object (`ai.intrinsic.test_cuboid_40x40x40`) and its own estimator
  (`ai.omts.test_cuboid_40x40x40_cube_estimator`). `vision.registration` uses
  the prompt "black cube" ("object on a table" scored 0.12 on the bed).
  `min_safe_z` follows the mockup bed (cube centre about 0.110 to 0.119 m;
  0.09 m or so).
* `grasp`: `approach_tilt_degrees: 55`, `yaw_symmetry_degrees: 90`.
* `cycle`: `workpiece_id: test_cuboid_40x40x40`,
  `workpiece_support_objects` gains the printer's bed (the mockup's
  `printer/heatbed_link`, or whatever the safe-box model names it),
  `approach_offset_z: 0.06`, `stop_after: load` (pick at the bed, release at
  A, as in step 6).
* `view` is the square view (`configs/rebot/real_arm/view.updates.pbtxt`).

Check: the cube's world object is the one the estimator moves (the app uses
`plan_cuboid_grasp`'s `target_scene_object_id`, not `update_object_pose`, so
7c's frame bug does not occur). A unit test asserts that the real config's
tree has no `PythonScript` node (G7).

*Demo:* the cube near the bed's front edge on the centreline (about 0.50 m
out). `omts_app --config=configs/rebot/app_config_real_perception.yaml` on the real arm,
with someone at the E-stop. The tree registers the estimator, moves to the
view, estimates, plans, picks, and releases at A. The host only submits the
tree. The 7e workarounds (the 5 s waits, parking the cube) are gone or
replaced by the config. G3 is still open, so watch the jaws.

*Done in code (2026-12-21), not run on the arm or in sim* (no arm, and the
cluster was busy). *Superseded on 2026-12-22:* `feat/rebot-real-door` made
`app_config_real.yaml` itself the D415 perception pick (run on the arm, then
home), so `app_config_real_perception.yaml` now holds only steps 2 to 5's
safeguards:

* The config holds only what differs from `app_config_real.yaml`. A config
  can now name a `base:` file: its sections are merged over the base's, key
  by key, and lists, scalars and `null` replace the base's value
  (`src/core/config.py`, `_read_layered`). The two files can't drift apart.
* The bed: `cycle.workpiece_support_objects` is unchanged. The real config's
  `robot.enclosure_object_name: printer` already excludes the whole printer
  against the part, so the cube may rest on any part of the printer model,
  whichever printer model the build uses.
* Tests: the config's values and that the rest is the real config's
  (`test_config`); the D415 pipeline built from it, with no `PythonScript`
  between capture and the grasp frames (`test_hardware_adapters`); the cycle
  (`test_behaviors`): register, view, estimate before open, pick, release at
  A, with the gripper and the printer excluded against the cube.
* G7, partly: the retry's dwell between tries is still a `PythonScript`
  (`create_dwell_task`), so a retry needs the code-execution pod. The pick
  itself doesn't. A wait skill would remove it; it is used by the machine
  adapter and the printer watch loop too.
* Not covered without a cluster: that each skill accepts its parameters. The
  hermetic contract test in `test_behaviors` (manifests against the real
  tree) covers only `omts_solution`. Extending it to `rebot_solution` is the
  first thing to do in step 2, which changes `plan_cuboid_grasp`'s
  parameters.

### Step 2: The tree refuses an estimate it can't pick

`ai.omts.plan_cuboid_grasp` gains optional inputs and fails with
`INVALID_INPUT` (so the perception `Retry` re-estimates) when one is broken:

* `workspace_min` / `workspace_max` (root, m): the part's centre must be inside
  this box, for example the printer's bed volume. This catches the print inside
  the printer and a cube on the table.
* `max_reach_m`: the grasp's distance from the base's axis, 0.50 m for the
  reBot (shoulder about 8 N·m, the RS06's indefinite hold). This is a proxy
  for a load check; a torque check against the actuator chain's gravity model
  is later work.
* `max_tilt_degrees`: the part must be upright (cube faces square within a few
  degrees in 7e).

Then a pre-check before the jaws open: `ai.intrinsic.preplan_motion` to the
pre-grasp and along the LINEAR approach, as the door tree does
(`src/behaviors/open_door.py`). A grasp that can't be planned then fails before
any move, instead of at the approach.

*Demo:* the cube at 0.62 m (beyond reach), then a dark print at the back of
the bed: the tree re-estimates, then fails before any arm move, with the
skill's reason in the executive's log. The cube back at 0.50 m: the pick runs.

*Limits done in code (2026-12-21), not run:* `plan_cuboid_grasp` takes
`workspace_min` / `workspace_max`, `max_reach_m` with `reach_origin_object`,
and `max_tilt_degrees`. The pure checks are `grasp_math.target_violations`,
and the skill fails with `TARGET_REFUSED` (2104), all broken limits in one
message, before it writes the part or a frame. The config section is
`vision.target_limits`, and it needs `frame_calculator: skill`, because the
script doesn't check them. Both the camera and the known-pose adapters pass
it. The real perception config's values:

* The workspace is `models/printer/safe_box.json`'s box at the measured
  placement (`real_arm/printer.updates.pbtxt`, origin (0.4565, 0.35), yaw
  +90°): x 0.250–0.584, y 0.226–0.488, z 0.09–0.20 m. It moves with the
  printer, so update it with each new placement.
* The reach limit is 0.55 m, not the 0.50 first planned. 7e's full cycle took
  the cube at 0.535 m (10.4 N·m at the grasp, about 20 s, inside the RS06's
  11 N·m for 200 s), and the trip was at 0.674 m. 0.55 m is about 10 N·m in
  7e's model. With the printer where it is, that leaves the back of the bed
  (about 0.68 m) out of reach, as 7e found.
* The tilt limit is 10° (7e: 1–2°).

`test_hardware_adapters` now checks that every keyword the adapter passes to
`plan_cuboid_grasp` is a field of its parameter message. That stands in for
the manifest contract test, which covers only `omts_solution`.

*Pre-plan done in code (2026-12-21), not run:* `grasp.preplan: true` adds one
`ai.intrinsic.preplan_motion` task right after the jaws open at `view`. It
plans the whole pick in order: pre-grasp, the LINEAR move in, the seat, the
attach, and the lift with the cube in the gripper. The planner simulates the
calls one after another (`PreplanMotionParams.skills`: "the order here is
important") and accepts `attach_object_to_robot`, so the lift is checked
with the part held. `Robot.build_preplan_task` now takes a sequence. It runs
after the open, not before, so the approach is checked with the jaws as wide
as they will be. It needs `robot.force_sensing: false`, because a
`move_to_contact` touchdown can't be pre-planned; the pick builder refuses
the combination. It's off in every other config.

What it doesn't do: a refused pre-plan fails the pick at `view`, and nothing
yet picks another grasp (a different tilt) or re-estimates. That's for step
4's way out, or a later Fallback over tilts, as the door tree does over its
swings.

### Step 3: Jaws that report what they did

* `ai.omts.open_icon_jaws`: instead of a fixed 0.5 s settle, poll the sensed
  width until it is within tolerance of the goal, or has not changed for about
  0.5 s (stalled), with the existing timeout. This replaces the 5 s wait.
* A close skill with the same wait (`ai.omts.close_icon_jaws`, or a mode of
  the same skill) that writes the stopped width to its result and to the
  belief world.
* A grasp check after the close: the stopped width within the part's size
  minus 2 mm and plus 2 mm (36 to 42 mm for the cube; 7e stopped at 38.8 to
  40.2). Outside that range: nothing held, or a jam, so the pick fails into
  step 4's way out.
* Optionally, upstream's `ai.intrinsic.enable_gripper` before the first jaw
  command (upstream `8013d28`; it clears faults from a cold start), if the
  reBot's gripper part accepts it.

*Demo:* the pick from step 1, no waits in the tree, the width in the log.
With no cube on the bed (the estimate faked by a test object at the same
pose), the grasp check fails and the arm backs out.

*Done in code (2026-12-21), not run:*

* **Waiting:** `skills/gripper/jaw_wait.py` reads the sensed width until it
  is within tolerance of the goal, or hasn't changed by more than 0.5 mm for
  0.5 s, or the timeout runs out. It counts polls (0.1 s apart), so tests
  drive it with lists of widths.
* **Moves: replaced by `feat/rebot-real-door` (merged 2026-12-22).** That
  branch moves every jaw, open and close, with `ai.omts.move_icon_jaws`:
  ICON's point-to-point move from ICON's own setpoint, because
  `move_gripper_joints` started from the sensed width and faulted ICON
  ([`REAL_ARM.md`, closing](REAL_ARM.md#closing-close_door_bt), C6). The open checks the sensed width after it;
  the close (`may_stop_short`) doesn't. It ran on the arm. This step's wait
  in the old open skill went with it.
* **Hold check:** `ai.omts.check_icon_jaws` is a new skill, installed with
  `--//:rebot_hardware=real`. It commands and writes nothing (ICON keeps the
  belief fingers in step, overwriting a write within 0.2 s): it waits for the
  jaws to stop and fails (`NOT_HELD`, 2312) under `min_width_m` ("nothing
  between the jaws") or over `max_width_m` ("something else, or they
  jammed"). It is what checks the close.
* **In the pick:** `GripperInterface.build_check_hold_task` returns `None`
  unless the gripper can tell. `IconJawsGripper` builds the check when
  `gripper.hold_min_width_m` and `hold_max_width_m` are set; the config
  requires close < min ≤ max < open. The pick runs it between the close and
  the attach. The real perception config sets 37.5–42.0 mm (7e: 38.8–40.2 on
  the cube, 36 on nothing).
* **Not done:** `enable_gripper` before the first jaw command. Whether the
  reBot's jaws, an ICON part, accept it is an open question that needs the
  arm.

### Step 4: A way out, and a known start

* Wrap the approach, close and lift in a `bt.Fallback`. On failure: open the
  jaws, LINEAR out to `pre_grasp`, `view`, then `home`, never home straight
  from the bed (G4). Make the failure visible: the cycle ends failed, so a
  watch loop does not count it as done.
* Lift straight after the grasp check, so nothing waits at the grasp pose
  (seconds above 8 N·m are inside the RS06 rating; the trips were holds of
  minutes).
* A joint-sync skill (`ai.omts.sync_joints_from_icon`, the code of
  `tools/world/sync_joints_from_icon.py --write`, run against ICON from the
  skill) as the tree's first node, so the planner starts from the arm's real
  pose after an E-stop, a fault recovery or a hand move (G5).

ICON disables motion on a motor fault, and no tree can recover from that.
Clearing faults, enabling and the E-stop stay with a person, by design.

*Demo:* the arm moved by hand between two runs; the second run starts
correctly without the host tool. The jaws blocked partway (a second object
beside the cube): the arm backs out through `view` to home.

*Known start done in code (2026-12-21), not run:* `ai.omts.sync_joints_from_icon`
(`skills/world/`) is the host tool's `--write`, run in the cluster. It reads
every named ICON part and checks each one against its world object before it
writes any of them, so a wrong part name leaves the world unchanged. Its
result gives each part's largest joint change. A preview changes nothing.
With `robot.sync_joints` (ICON instance, and a part-to-object mapping), the
Robot adapter builds it and the tree runs it first, before the registration
and before any motion. The real perception config sets
`{arm: rebot, gripper: gripper}`. The known-pose config, which has already
run on the arm, does not. The real build (`--//:rebot_hardware=real`)
declares the skill. The host tool stays for looking without writing. Not yet
in the door tree (`open_door_bt`).

*Way out done in code (2026-12-21), not run:* `grasp.back_out_on_failure`
wraps everything from the move to the pre-grasp to the lift (including the
hold check) in a `Fallback`. If any of it fails, the arm:

1. opens the jaws;
2. detaches the part, best effort, since it may have been attached;
3. backs off LINEAR along the tool's −Z by `approach_offset_z`, with the
   gripper and the printer excluded against the part;
4. moves to `view`;
5. fails the pick (`bt.Fail`), so the cycle doesn't count as done.

Two changes from the plan:

* **The back-off is along the tool axis, not to `pre_grasp`.** The failure
  can come anywhere from `view` to the grasp, and the way the tool came in is
  the one direction that's safe from all of them.
* **It ends at `view`, not `home`.** In 7e, home from the bed failed to plan
  and home from `view` worked, and `view` is where the next run starts. The
  cycle's own end (the release at A) is unchanged.

A failure of the back-out itself (say, the back-off refused) leaves the arm
where it stopped and fails the tree; then a person steps in. The pre-plan
(step 2) runs before the `Fallback`, so a refused plan fails at `view` without
backing out. Needs `robot.force_sensing: false`; on only in the real
perception config.

### Step 5: Perception that doesn't hang the cycle

* A timeout on the estimate, so a hung request fails into the `Retry`. Use the
  skill's execution timeout if `estimate_pose_multi_view` honours it; if not,
  a `bt.Parallel` with a timer. Confirm which one on the cell.
* Optionally, estimate twice and require agreement within a few mm (the shelved
  `shelf/estimate-loop`, `f5652b1`, has the statistics; on the cluster it
  would be a small skill comparing two results). 7d showed estimates repeat
  within 1.5 mm, so this mostly catches a wrong object.

*Demo:* the estimator's pod deleted while the tree is estimating: the tree
retries and finishes once the pod is back, or fails cleanly after its tries,
without leaving the arm anywhere but `view`.

*Timeout done in code (2026-12-21), not run:* `vision.estimate_timeout_s` sets
the estimate call's `execute_timeout` (`BehaviorCall.skill_execution_options`,
through the SDK action's `execute_timeout`). The executive checks it, so no
`bt.Parallel` or timer is needed. A timeout fails the estimate, and the
`Retry` around capture, estimate and plan applies. The real perception config
sets 60 s; an estimate took about 6 s (HANDOFF.md, 5h). Still to confirm on the
cell:

* whether the executive cancels a hung estimate, or only stops waiting for it;
* whether the next try reaches a working estimator, or the same hung pod.

If it reaches the hung pod, the tries run out and the pick fails at `view`.
That's cleaner than a hang, but a person still deletes the pod.

*Agreement check: not done.* Estimates repeated within 1.5 mm in 7d, and step
2's limits already refuse a wrong object outside the workspace or out of
reach, as in 7e. A second estimate would add about 6 s a pick, and would catch
only a wrong object inside the limits. That's left for later, if a run shows
the need.

### Step 6: The tree lives on the cluster

Install the cell's tree as a process asset, so it runs without `omts_app`
connected. `feat/process-asset-rule` has the path: `bazel/process.bzl`
(`intrinsic_process`), and `tools/cell_process/export_cell_process.py`
(`55469bd`), which exported the cell's tree and ran it on the executive. That
step is paused in `CLUSTER_NATIVE_HANDOFF.md` (C3); re-check what paused it.
Later, the printer watch loop (`src/behaviors/printer_watch.py`) can start the
pick when a print is ready.

*Demo:* the process started from the Flowstate frontend or `inctl`, with no
host process running; the cube is picked and released at A.

*Stored-process route done in code (2026-12-21), not run:*
`omts_app --save_process=<id>` builds the same tree, gives it asset metadata
(vendor OMTS, not a subprocess) and stores it with `solution.processes.save`
instead of running it. C3 found on 2026-11-19 that this works
(`executive.run(solution.processes[id])` ran a stored tree) and that a deploy
removes it, so it is stored again after each deploy, a step like the
registration once was. It refuses `--simulation_mode` and `--reset_sim`, which
belong to a run, and anything that is not an asset id, before it connects.

The other route, a manifest declared with the solution so it survives a
deploy, needs `feat/process-asset-rule`'s `intrinsic_process` rule and an
export from a deployed solution. That's what paused C3: SBL resolves skills
from a connected solution, so a hermetic build can't generate the manifest.
It's left until a stored process proves itself on the cell. Things to check
there:

* whether the stored tree keeps the estimate's `execute_timeout` (step 5);
* ~~whether the tree finds its frames and skills when started on the
  cluster~~ (yes, the demo below);
* ~~whether a failure shows as the process failing~~ (yes, FAILED; the
  back-out's own `bt.Fail` is not yet run).

*Step 6 demo in Gazebo (2026-12-22):* on a single-node simulation cluster
with the known-pose sim config (below), `omts_app --save_process=ai.omts.rebot_pick`
stored the tree. `inctl asset list` showed it, and `inctl process get` read it
back: 515 lines, with the pre-plan, the back-out's `Fallback` and `Pick
Failed`. It has `PythonScript` nodes: the sim pinch gripper's dwells, stored
as `execute_code`, which ran on the cluster. (Before 2026-12-22 this note said
there were none; the search used the wrong name.)

* **Run:** one SDK call, `executive.run_async(solution.processes[id])`,
  submitted it and returned at once. With no host process attached, the
  operation went RUNNING to SUCCEEDED in about 40 s. The part was let go at
  `outfeed_0` (see below for where it came to rest in Gazebo).
* **Failure:** with the door closed, the same process failed in 3 s:
  `preplan_motion` refused the pick, the operation ended FAILED, and the arm
  stayed at `park_left`.

So a stored process keeps its frames, skills and collision rules, and a
refused pick shows as the process failing. Still open:

* **Starting it:** `inctl` has no command that starts a process, and the
  local cluster has no frontend, so starting one takes a call to the
  executive. An `omts_app --run_process=<id>` that only submits would do it.
* **Baked-in values:** the known-pose tree holds the part's pose from when it
  was stored. The perception tree estimates it each run, so it has no such
  limit.
* **The estimate's `execute_timeout`** in a stored tree (no estimator in this
  cluster).
* **Deploys:** a deploy still removes the process.

*Belief against Gazebo (2026-12-22):* each object's pose in the belief world,
and each frame on a link, was compared with Gazebo's live poses (the world's
`pose/info` topic; its `scene/info` service returns the spawn-time poses).
Before and after a run, the arm's flange, the gripper, the camera, the door's
frames and the printer agree within 0.01 mm. Only the part differs, as
follows.

* **Outfeed (the first runs):** the part was released 20° off level, one edge
  6 mm into the ground. The outfeed frames assume the sim cell's 75° grasp,
  and the config grasps at 55°. In Gazebo it settled flat, 8 mm away
  (12.7 mm from its place frame).
* **A (the real arm's release, since):** the sim config now lets go at A, in
  the air in front of the printer. The process ran in 33 s, then home. The
  belief world keeps the part where it was let go (z 0.131, 5° off level). In
  Gazebo it fell 116 mm and landed flat on the ground, 2 mm from directly
  below, its yaw unchanged.

After a drop the belief world does not know where the part is; on the real arm
the next pick finds it with the camera.

### In simulation (2026-12-22)

`configs/rebot/app_config_sim_known_pose.yaml` runs the pick without the pose
estimator (known-pose), with the pre-plan and the way out, in the real
cell's layout: `--//models/printer:layout=real_cell
--//models/printer:bed=mockup --//models/printer:collision=safe_box`, the
door open, the arm at `park_left`, and the real arm's A
(`real_arm/a_frames.updates.pbtxt`): picked from the mockup bed, let go at A
and home, the real arm's cycle. It passed on a cluster without a GPU, first
releasing at `outfeed_0` (20° off level, see above). On the way there the
pre-plan refused three setups at `view`, before any motion, each time for a
real reason:

* the Core One bed, where the part sits inside the bed;
* a 75° approach, where the open finger goes into the bed;
* no part↔printer exclusion, where the held part touches the safe box's floor
  it rested on.

The real config already has the fixes: `bed=mockup`, tilt 55 and
`enclosure_object_name: printer`. Not run in sim: the joint sync and the hold
check (real-hardware skills), the estimate timeout (no estimator), and the
back-out's own path.

### With the door (2026-12-22)

One tree now opens the door, runs this cycle and closes the door; it was
stored and run the same way. See `CLUSTER_DOOR_CYCLE.md`.

## 5. What stays off the cluster

* The E-stop, power cycles, `inctl icon clear-faults` and `enable`: a
  person.
* Motor temperatures: the arm module does not report them (`chain_cli
  monitor` reads them only with the solution stopped). Reporting them from the
  hardware module, and a skill that refuses to start the pick when hot, is
  later work.
* Offline planning and measurement: `view_scan`, `kin.py`, the sag series,
  the safe box, calibration. These set the config's numbers; they are not part
  of a run.
* Recovering a stuck pod (`rs-icon-0` on the old module, the estimator) after a
  redeploy: an operator check, listed in `REBOT_OMTS_APP.md`.

## 6. From other branches

* `origin/main` (upstream, not merged here; the branch forks at `3434961`):
  * #187 (`1a60896`) adds `vision.pose_in_root_frame` for the script path. It
    isn't needed while the real cell uses the skill path.
  * #188 and #193 add the `enable_gripper` pattern (step 3).
  * #178 (`f897c36`) runs MoveIt as a planning service, and #175 adds a mesh
    grasp skill, with `origin/mschweiger/mesh-grasp-real` making it work on
    real hardware. Both are worth taking once the cube pick works, for parts
    that aren't cuboids. They aren't needed for the cube.
* `feat/preload-printed-model`: a tree that waits for the printed part
  (`3ad4ba4`) and registration and part creation done in the tree (`3387ea1`,
  `98f1ea1`). This is the same pattern for the printed part, for when the cube
  is replaced by a print.
* `fix/printer-wait-first-observation` (`4fe610f`): a wait's first observation
  gets the full RPC timeout. Apply the same rule to step 3's jaw wait.
* `shelf/estimate-loop` (`f5652b1`): an estimate loop on the host, which
  cancels a tree left `RUNNING` by an earlier run. `omts_app` should do the
  same before it submits.

## 7. Open questions

* Is `move_robot`'s planning failure from the pre-grasp to `home` (7e) a
  collision on the request? Step 4 avoids it by going through `view`, but the
  cause is unconfirmed.
* Does the executive cancel a hung `estimate_pose_multi_view` at its
  `execute_timeout`, or only stop waiting for it (step 5)?
* Does `enable_gripper` work with the reBot's jaws as an ICON part, or only
  with pinch-gripper services (step 3)?
* What paused C3 (process assets), and does it still apply (step 6)?
