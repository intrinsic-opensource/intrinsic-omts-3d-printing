# The full cycle with the door, as one tree on the cluster

Plan (2026-12-22) for one behavior tree that opens the printer's door, picks
the part from the bed, lets it go at A, closes the door and goes home. It
builds on the stored pick in `REAL_ARM_CLUSTER_PICK.md` (step 6, and the
known-pose sim config), and on the door trees in `REAL_ARM_DOOR.md` and
`REAL_ARM_DOOR_CLOSE.md`. Today these run as three separate trees from three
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

* **The door closed at the start.** Apply, with `--reset_sim`:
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
   Then record the results in `REAL_ARM_CLUSTER_PICK.md`, including a
   correction: its step 6 note says the stored pick has no `PythonScript`
   node, but it has the gripper's dwells, as `execute_code`, and they ran
   on the cluster.

## 4. Later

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
