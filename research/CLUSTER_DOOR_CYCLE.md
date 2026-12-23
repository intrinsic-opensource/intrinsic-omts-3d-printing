# The full cycle with the door, as one tree on the cluster

Plan (2026-12-22) for one behavior tree that opens the printer's door, picks
the part from the bed, lets it go at A, closes the door and goes home. It
builds on the stored pick in [`REAL_ARM_CLUSTER_PICK.md`](REAL_ARM_CLUSTER_PICK.md) (step 6, and the
known-pose sim config), and on the door trees in [`REAL_ARM.md` section 4](REAL_ARM.md#4-door-open-and-close). Today these run as three separate trees from three
host tools: `tools/printer:open_door_bt`, `omts_app` and
`tools/printer:close_door_bt`. The goal is one tree that `omts_app` builds and
stores as a process (`--save_process`), which the cluster then runs with no
host process attached. Simulation first, on the real cell's layout. Each step
ends in a demo (`CLAUDE.md`, Workflow).

## 1. The tree

```
Sequence "Open door, tend, close door"
├─ Open the printer door   build_open_door_tree: look, locate, grasp the bar,
│                          swing to 90°, release, back off, park_left
├─ Cycle, then park_left   the existing cycle: pick on the bed, let go at A,
│                          home (unchanged)
└─ Close the printer door  build_close_door_tree: grasp at 90°, push back
                           along the arc to 20°, release, back off, park_left
```

Both door trees already exist (`src/behaviors/open_door.py`). They are built
from the config's `door` section and are made only of installed skills, plus
the pinch gripper's dwell. The work is composing the three parts under one
root.

* **Config.** A new key, `cycle.with_door: true`. It needs a `door` section.
  The sim known-pose config (`configs/rebot/app_config_sim_known_pose.yaml`)
  turns it on. Without the key every config builds the tree it builds today,
  so the `omts` and `lab_bb_01` cells and the other reBot configs are
  unchanged.
* **Where.** `build_machine_tending_behavior_tree` takes the open and close
  nodes and puts them around the cycle, or around the loop when there is
  one: the door opens once and closes once per run. They go after the joint
  sync and the estimator registration, which stay first, before any motion.
  `omts_app` builds the door nodes when `cycle.with_door` is set.
* **Grippers.** The door steps use the door's gripper: `door.open_width_m`
  (50 mm around the 16 mm bar), and in sim the belief fingers written to that
  width after each open (`BeliefOpenWidthGripper`). The pick keeps the
  cycle's gripper. `build_door_gripper` moves from
  `tools/printer/open_door_bt.py` to `src/behaviors/open_door.py`, because
  `src/` must not import from `tools/`. The two door tools then import it
  from there.
* **Joins.** The opening tree ends at `door.home_joint_configuration`
  (`park_left`). The cycle starts there, as the stored pick does today, and
  ends at `cycle.home_joint_configuration` (`park_left`), where the closing
  tree starts. Each swing writes the belief door afterwards (90° after
  opening, 20° after closing), so the pick plans against the open door and
  the closing tree starts from the door at its stop.
* **Failures, first version.** Any failure fails the whole tree. The door
  trees release the bar, back off and go home before they fail. The pick
  backs out to `view` (`grasp.back_out_on_failure`). If the pick fails after
  the door has opened, the door stays open and the tree ends FAILED.
* **Known pose.** The known-pose tree reads the part's pose when it is
  built. The opening tree's locate rewrites the printer's pose from the
  marker. The part sits in the root frame, so its pose does not move with the
  printer. In sim the measured printer pose matches the configured one, so
  the grasp is unaffected. On the real arm the camera finds the part after
  the door opens, so this does not apply there.

## 2. The simulation setup

The cluster is a single-node simulation cluster without a GPU. Two things
differ from the stored pick's setup.

* **A passive hinge.** By default Gazebo holds the door hinge at the belief
  value (`models/printer/BUILD`), so the arm cannot swing the door. Deploy
  as `tools/printer/demo_open_door.sh` does:

  ```bash
  bazel run //:rebot_solution -c opt --//models/printer:door=closed \
    --//models/printer:hinge=passive --//models/printer:layout=real_cell \
    --//models/printer:bed=mockup --//models/printer:collision=safe_box \
    -- --address=<cluster>
  ```

* **The door closed at the start, before every run.** Apply, with
  `--reset_sim`, before each run of the stored process, not only after a
  deploy: after a run Gazebo's door reopens to about 46-49° (section 4) while
  the belief says shut, and the next run's opening tree locates the printer
  from the marker on that door. Apply:
  * `printer_real_cell`;
  * `real_arm/named_configurations`;
  * `real_arm/a_frames`;
  * `printer_door_closed` (instead of `printer_door_open`);
  * the arm at `park_left`.

A deploy removes stored processes, so the process is stored again after
every deploy.

Without `sync_door` (a host process), the belief door follows Gazebo's only
at the trees' own writes after each swing. That is enough for planning, since
nothing plans during a swing.

## 3. Steps

1. **Camera probe on the cluster.** Redeploy with the passive hinge and the
   door closed, then run `open_door_bt --stop_after=locate --door_is_closed`.
   (`--door_is_closed` is needed because the host cannot read Gazebo here.)
   The cluster has no GPU, and its cameras publish only when triggered, so
   only the detector shows whether the camera renders the marker.
   *Demo:* the printer is located from marker id 1, and the arm is back at
   `park_left`. If the marker is not found, the sim config sets
   `door.detect: false`: the arm moves to `door.look_joints` and the printer
   keeps its configured pose. The rest of the plan is the same.
2. **The tree, hermetic.** `cycle.with_door` and its checks, the combined
   tree, and `build_door_gripper` in `src/`. Tests check:
   * the root's three parts, in order;
   * that the joint sync and the registration still come first;
   * that the door steps use the door's gripper widths;
   * that a config without the key builds the tree it built before;
   * that `with_door` without a `door` section is refused.

   *Demo:* `bazel test //tests/...` and `bazel build --nobuild //...`.
3. **A direct run on the cluster.** `omts_app` with the sim config, from the
   door closed, the part on the bed and the arm at `park_left`.
   *Demo:* the run SUCCEEDED, and the belief world agrees with Gazebo:
   * the door near 20° in both;
   * the part on the ground below A (the release is in the air, so the
     belief keeps it at A; an expected difference);
   * the arm at `park_left`;
   * the arm, gripper, camera and printer within 0.01 mm.

   The comparison script gains the door angle: Gazebo's `door_link`
   against the belief hinge joint.
4. **The stored process.** `omts_app --save_process=ai.omts.rebot_cycle`,
   started with one executive call, then the same comparison.
   *Demo:* SUCCEEDED with no host process attached, and the same checks
   as in step 3. A second run with the part out of reach must end FAILED,
   with the door open and the arm backed out.
   Then record the results in [`REAL_ARM_CLUSTER_PICK.md`](REAL_ARM_CLUSTER_PICK.md), including a
   correction: its step 6 note says the stored pick has no `PythonScript`
   node, but it has the gripper's dwells, as `execute_code`, and they ran
   on the cluster.

## 4. Results (2026-12-22)

All four steps were run, on the single-node simulation cluster without a GPU
(the passive hinge, the door closed at the start).

1. **Camera probe: done.** `open_door_bt --stop_after=locate` located the
   printer from look pose 1, 1.7 mm from Gazebo's pose: the camera renders
   without a GPU, and the sim config keeps `door.detect: true`.
2. **The tree: done** (`7fa77e7`). `cycle.with_door`,
   `open_door.build_door_cycle_nodes` and `build_door_gripper` in `src/`;
   tests in `test_behaviors`, `test_open_door_behavior` and `test_config`.
3. **Direct run: SUCCEEDED** in about 90 s. Gazebo's door, read every 0.5 s
   from the `pose/info` topic:
   * opened from 0 to 88.7° (the target is 90);
   * the closing push brought it down to 22.2° (the release is at 20);
   * after the release, while the arm backed off and went home, it swung
     back open to 46°.

   The rest agreed with the belief world: the arm at `park_left` and the
   gripper within 0.04 mm, the printer 1.7 mm off (the locate's measurement).
   The part was let go at A and landed flat below it, an expected difference
   for a release in the air.
4. **Stored process: SUCCEEDED.** `ai.omts.rebot_cycle`, 2,263 lines, ran
   in about 2 min 20 s with no host process attached. The door traced the
   same way: 89.4°, then 20.6°, then 46° after the release, settling at
   49.3°.

   The failure check, `ai.omts.rebot_cycle_unreachable` (stored with the
   part moved out of reach in the belief world), ended FAILED in 39 s:
   * the door opened, every door step succeeding;
   * the pick failed at its first node, "Known-Pose Grasp Frame Update",
     before any motion towards the part;
   * the arm was at `park_left`, and the door open (89.7° in Gazebo, 90 in
     the belief), as section 1 says for this version.

**Finding: the door reopens after the closing release.** This is in Gazebo
only, and only when the same run opened the door first. Run alone after a
reset that sets the door open, the closing tree leaves the door at 20.4°.

The difference is the handle's turning bar (`crank_pivot`). With the passive
hinge it spins freely in Gazebo, and the belief world does not track it
([`REAL_ARM.md`, closing](REAL_ARM.md#closing-close_door_bt), "The bar's turn at 90 deg"). After the combined
runs the bar was turned 153° and 171° from the closed-door reset's angle. A
reset puts the bar back at the configured angle, so the closing tree alone
grips a bar where the model says it is. After an opening pull the bar is
wherever the pull left it. The release or the back-off then drags the door
open again, over about 4 s.

On the real cell the magnet shuts the door from 20 to 40°, so 46° would stay
open. Open questions:
* what in the back-off drags the door: the Gazebo fingers opening fully
  (about 102 mm, against the belief's 50 mm), or the turned bar;
* whether the real bar turns the same way during a pull.

### Where the hinge leaves the door (2026-12-22)

The sim does not need to shut or hold the door by physics. The real hinge
does that: it is biased to its 90° stop, and the magnet shuts the door from
the 20° release. Two door settings now say so:
* `door.rest_after_open_deg` (90 in the sim known-pose config);
* `door.rest_after_close_deg` (0).

Each tree writes its angle to the belief door after it releases the bar and
backs off. The cycle between them plans against the door at its stop, and the
belief ends with the door shut.

The writes reach the belief world only. Nothing syncs a belief joint write
to Gazebo; a sim reset does, but not from a tree. The held hinge
(`--//models/printer:hinge=held`, Gazebo driving the door to the belief
joint) was tried and dropped:
* the arm could not swing the door against it (14° at most);
* the part stayed in the printer while the tree reported success;
* the tree's writes did not move it either.

So the sim keeps the passive hinge. The door is judged by the belief, and
Gazebo's angle is for information.

Run on the cluster as the stored `ai.omts.rebot_cycle`: SUCCEEDED in about
1 min 35 s.
* **Gazebo's door:** 0 → 89.1° → 20.1° at the release → 46.1°.
* **Belief door:** 90° during the cycle, 0° at the end.
* **Everything else:** the arm and gripper within 0.01 mm, the part on the
  ground below A.

## 5. Later

* **Close the door after a failed pick.** A fallback around the cycle that,
  on failure, goes home, closes the door and then fails, so the printer is
  not left open.
* **The real arm.** `cycle.with_door` in the real-arm config. A real printer
  has no door sensor, so the opening tree's precondition (door closed) and
  the closing tree's (door at its stop) rest on the operator's word, as
  `open_door_bt --door_is_closed` and `close_door_bt --door_is_open` do
  today. A stored process needs that check before it starts, outside the
  tree.
* **A belief door during the swings** without `sync_door`, if anything ever
  needs to plan mid-swing.
* **The reopening after the closing release** (section 4): Gazebo's door
  ends near 46° while the belief says shut. The next run's opening locates
  the printer from the door's marker, so every run needs the closed door
  applied with `--reset_sim` first (section 2).
