# Real arm opens the printer door

Plan for step 8 of `research/REAL_ARM_HANDOFF.md`: the real reBot finds the
printer by the ArUco marker on its door handle and pulls the door open, with
the door behavior of PR #15 (`src/behaviors/open_door.py`,
`tools/printer:open_door_bt`; simulation history in `research/HANDOFF.md` 5f).
Started 2026-12-18.

## Where it starts

* **The cell** (commit `0e80a52`): the printer mockup with its front face
  250 mm ahead of the base and the face's centre 350 mm to the robot's left,
  facing the robot's right (origin (0.4565, 0.35), yaw +90 deg, tape). The
  spot was chosen offline so that the door, at its 90 deg stop, clears the
  robot's base by 12 cm (the door slab, handle ignored), a view within the
  joint limits sees the whole bed under the front crossbar, and a grasp at the
  bed's front edge holds the shoulder at about 10.7 N·m. Not yet checked with
  the camera.
* **The arm:** the real B601-RS under ICON (steps 1-6), the D415 on the wrist
  with a measured, not calibrated, mount (step 7), the jaws through
  `IconJawsGripper`. The camera pose differs between views by about 5-9 mm
  (7e).
* **The door behavior** is built only from installed skills, and every piece
  it needs is in this branch: `ai.omts.detect_aruco_markers`,
  `ai.omts.generate_arc_frames`, `ai.intrinsic.preplan_motion`. It takes the
  gripper through `GripperInterface` and the camera by name
  (`door.camera_name`, `door.rgb_sensor`), so the real jaws and
  `realsense_camera` (colour sensor `rgb`) plug in through config.

## What does not carry over from the simulation

| Item | Simulation | Real cell |
| --- | --- | --- |
| Joint values | `door.look_joints` and the fallbacks are for the old Seeed model's conventions (joint2 negative) | joint2 and joint3 run 0 to 3.14 since step 2: every joint value must be recomputed |
| Printer pose | d 0.80, straight ahead (door-test layout) | beside the arm, (0.4565, 0.35) |
| Door range | target 130 deg, fallbacks 115, 90, 60 | a real Core One door on its own hinge, with a stable position at 90 deg: the target |
| Handle and marker | design G, simulated | design G printed; the 74 mm marker printed |
| Camera | the Orbbec model, an assumed mount | the D415, measured mount, 5-9 mm pose spread |
| Gripper | pinch gripper, closes in about 1.5 s | ICON jaws, 0.45 N·m cap, a close takes about 10 s |
| Door state | Gazebo measures it | no sensor: the operator says closed (`--allow_real --door_is_closed`); a weak magnet holds it shut |
| Config | `configs/rebot/app_config.yaml` has a `door:` section | `app_config_real.yaml` has none |

## Accuracy budget

Design G leaves about ±10 mm of sideways grasp zone on the bar (14.9 mm to
the handle in its CAD check; `research/HANDOFF.md` 5f.13). What uses it up:

* camera pose (mount, encoders, sag): 5-9 mm between views today;
* the marker's pose on the plate as fitted, and its printed size (1 mm of
  size is about 2.5 mm at the bar);
* the hinge axis in the model against the mockup's (it sets the arc: an
  error there strains the arm during the pull, the free-spinning bar takes
  only the rotation).

Step 8a measures the marker and the hinge by hand, and 8b checks the
marker's printer pose against the tape and against itself, before anything
touches the door. Step 8d measures what reaches the bar with the jaws open;
above 5 mm, the camera is calibrated first.

## Steps

Each step ends in a demo. Every step that moves the arm needs the user at the
e-stop.

### 8a: the real door in the model (nothing moves)

From the measurement drawing, measure the real door by hand (calipers and
square): the marker's centre to the hinge pin's axis and to the bar, the
marker's printed size. Put the measurements in the shared printer model with
the hinge limited to 0-90 deg, and add a `door:` section to
`app_config_real.yaml` (`camera_name: realsense_camera`, `rgb_sensor: rgb`,
target 90, no fallbacks, the door's 10 mm close width).
*Demo:* RViz with the corrected door, closed and at 90 deg, beside the
model's old door.

**Measured (2026-12-18)**, against the drawing
(`~/omts-tools/figures/door_measure.png`, model values from the Core One
mesh with design G's handle), in mm:

| # | What | Model | Real |
|---|---|---|---|
| A | Marker side | 74.0 | 74 |
| B | Marker centre to the hinge pin axis, across the door | 276.9 | 283 |
| C | Hinge pin axis to the marker face, depth | 40.7 | 32 |
| D | Marker centre to the bar centre, across | 177.1 | as model |
| E | Bar centre below the marker centre | 34.2 | 34 |
| F | Bar centre behind the marker face | 8.2 | as model |
| G | Marker centre above the printer's bottom | 479.7 | 476 |
| H | Marker centre to the door's free edge | 79.7 | as model |
| I | Door at its rest, to the front face | 90 deg | as model |
| J | Marker tilt | 0 | as model |

The handle matches its CAD (D, E, F, H) and the pin does not: the real pin is
6.05 mm further out across the door and 8.7 mm further forward than the
mesh's, and the door sits 3.7 mm lower. In the model (`src/core/door.py`
`DOOR_SHIFT`, `models/printer/3d_printer.sdf`) the pane, the handle and the
marker keep their place in the printer frame and the hinge moves to (0.18005,
0.2137, 0.27531); every door-frame pose is shifted by (-0.00605, -0.0087).
The real pin is then 1.2 mm in front of the pane's outer face and 2.2 mm in
from its hinge-side edge. B was measured again with the door open: 283 mm.
The real door turns about its edge, almost exactly. The Core One door mesh
draws a hinge block with a pin hole at (0.1784, 0.2087), 3.9 mm in from the
edge and in the glass's plane (`~/omts-tools/figures/hinge_zoom.png`): B
281.4 and C 37.0 from it. The tape values were kept (decision, 2026-12-18),
so the mesh's drawn hinge block turns about a point 5 mm in front of its
hole; only the visual looks off. With the door at its 90 deg stop, the
marker centre should be 290 mm in front of the front face's plane (285 with
the pin at the hole), a check for 8b. The hinge is limited to 0-90 deg (decision 16) by
a new joint convention: q = pi/2 - door angle, closed at the upper limit
1.5708, open 90 deg at q = 0, so the model's own pose is the door at rest.
The old range let the pane into the frame past 136.3 deg; that is gone. The
simulated door config (`configs/rebot/app_config.yaml`) follows: target 90,
fallback 60, 36 waypoints, the marker 3.7 mm lower.

### 8b: the marker through the D415 (the arm moves to look poses only)

Solve a look pose and its fallbacks offline: any pose that sees the whole
marker, inside the joint limits and clear of the door and the printer. From
each, run `detect_aruco_markers` alone a few times.
*Demo:* the marker's printer pose within 10 mm and 2 deg of the tape pose, and
repeated detections (several captures, each look pose) within 3 mm and
0.5 deg of each other.

### 8c: look and locate as the tree

`open_door_bt` with a stop after the locate step (a flag to add): open the
jaws, move to the look poses, detect, write the printer pose into the belief.
*Demo:* the belief printer moves to the marker's pose; RViz shows the door's
arc frames on the real handle.

### 8d: approach, jaws open, no close

The tree up to the grasp pose with the jaws open, then stop (another stop
point). Read the fingers against the bar: calipers and photos, and the
encoders.
*Demo:* the open fingers straddle the bar; the sideways and depth offsets are
measured.

### 8e: close and pull a short arc

Close on the bar, swing 10-15 deg at reduced speed, release, back off. Watch
the joint torques in the module log: a hinge axis that is off strains the arm
through the arc. The jaws' 0.45 N·m cap should let the bar slip before the
arm can bend anything; check that on the bench first.
*Demo:* the door opens 10-15 deg, the arm lets go and backs off, the belief
door at the commanded angle.

### 8f: the full swing to the stop

Target 90 deg, the hinge's stable position.
*Demo:* the door open at 90 deg, the arm home.

### 8g: the door, then the part

Open the door, then the cube cycle from `view` (7f).
*Demo:* one run: door opened, cube picked and set down. The door is closed by
hand afterwards: the tree only opens it.

## Risks

* **A rigid arc against a real hinge.** ICON drives positions; if the model's
  hinge axis is off, the pull fights the door. Keep the first pulls short and
  slow, watch the torques, and trust the jaws' cap to slip.
* **Shoulder load.** The handle sits at the front face, closer than the bed,
  so the pull should load the shoulder less than the grasp; it is checked
  offline in 8b, before the first pull.
* **The magnet.** A weak magnet holds the door shut; the user judges its force
  negligible. The pull-only rule (about 30 N on the handle,
  `research/HANDOFF.md` 5f.13) is not modelled.
* **No door sensor.** A cancelled run leaves the belief door at the last
  commanded angle; recovery is by hand (`src/behaviors/open_door.py`, "After a
  cancelled run").

## Answered (2026-12-18)

* The design G handle is printed and the 74 mm ArUco marker is ready.
* The door is a real Core One door on its own hinge.
* A weak magnet holds it shut; the hinge has a stable position at 90 deg,
  which is the target.

## Decisions (2026-12-18, round 1)

1. **Target 90 deg, no fallbacks:** `target_deg: 90`, `fallback_deg: []`. A
   90 deg swing that cannot be planned releases, backs off and fails; a short
   pull is still possible per run with `--target_deg`.
2. **Stop points in the tree:** `build_open_door_tree` gets `stop_after`
   (`locate`, `approach`, `swing`), `open_door_bt` a matching `--stop_after`,
   so 8c and 8d run the same tree as the full run, cut short.
3. **A robot-wide speed scale:** velocity and acceleration scales in the
   config's robot section, applied to every `move_robot` (door and cube
   cycle), 0.25 for the first pulls; `open_door_bt` takes a per-run override.
4. **The door's own close width, 10 mm:** the jaws stall on the 16 mm bar and
   their 0.45 N·m cap sets the grip force (about 25 N).
5. **One gripper factory:** `omts_app`'s builder (which knows `icon_jaws`)
   becomes a shared function used by `omts_app`, `open_door_bt` and
   `watch_printers_bt`.
6. **The door measured by hand only (8a):** calipers and square, the marker's
   centre to the hinge pin and to the bar; no camera check of the door.
7. **Hand-eye calibration only if needed:** 8d measures the jaws-to-bar
   offset with the jaws open; calibrate if it is above 5 mm.
8. **The magnet is negligible:** no breakaway measurement.
9. **A branch for step 8:** `feat/rebot-real-door`, from `0e80a52`.

## Decisions (2026-12-18, round 2)

10. **A measurement drawing first:** the closed door with the design G handle
    from the model, the points to measure with calipers and square and the
    model's value beside each.
11. **The shared model changes to the measured door:** the printer SDF and the
    door config follow the real door, so simulation and the real cell agree;
    the simulation demos are re-run.
12. **Look poses solved offline:** any pose that sees the whole marker will
    do (few constraints); solved offline and written as `door.look_joints`
    and its fallbacks.
13. **8b passes** when the marker's printer pose agrees with the tape pose
    within 10 mm and 2 deg, and repeated detections (several captures, each
    look pose) agree within 3 mm and 0.5 deg.
14. **Gazebo before hardware:** every code and model change passes unit
    tests, analysis and `demo_open_door.sh` to 90 deg, with each `stop_after`
    point, before anything runs on the real arm.

## Decisions (2026-12-18, rounds 3 and 4)

15. **A Gazebo layout matching the real cell:** a new
    `--//models/printer:layout` value with the printer where the real one
    stands (front face 0.25 m ahead, 0.35 m to the left, yaw +90); the
    door-test layout (d 0.80) stays as it is.
16. **The model's hinge limited to 0-90 deg open**, the real door's working
    range; it also takes the past-136.3 deg wall overlap (5f.10) out of the
    model.
17. **No regression runs for the other cells** (`omts`, the reBot layouts):
    the printer changes are harmless to them.
18. **No PR until 8f works:** the branch stays local until the real door
    opens to 90 deg.
19. **The door tree ends at home**, after the back-off, on the success and
    the release-and-fail paths alike.

## Decisions (2026-12-18, round 5: moves to and from home)

Any move to or from home may meet the printer: today's home is 5.2 cm from
its side wall in the model, and a move home from the pre-grasp failed to plan
on 2026-12-18 (in 4 ms, reason unknown).

20. **A new home, turned left, and the rest pose with it:** `home` becomes
    joint1 -1.5708 with the rest as today (today's `park_left`; 15.1 cm from
    the printer's front dial in the model), for the door tree and the cube
    cycle alike. The arm module's `rest_pose` moves to the same pose, so the
    motors turn off cleanly there and a power cycle can be done at home. To
    check on the arm: joint1 reads -1.57 correctly after a power cycle there.
21. **Planner checks on the tree's own paths only:** the Gazebo runs of the
    door tree and the cube cycle in the real-cell layout must plan every move
    they make, home included; no sweep over failure poses, and the 4 ms
    failure is not reproduced on its own.

The planner avoids the printer only as well as the belief world describes it:
the real build keeps the safe-box collision flag, the printer pose (tape, then
the marker's), and the belief door angle (written closed before the run, the
commanded angle after each swing). Every move to or from home is a planned
`move_robot` with full collision checking.

Fact checked: `ai.intrinsic.move_robot` takes per-segment `joint_limits`
(`JointLimitsUpdate`: velocity, acceleration, jerk), so the speed scale is the
arm's application limits times the factor, per move.

## Work order

1. Branch `feat/rebot-real-door` from `0e80a52`.
2. The measurement drawing (10); the user measures the door (6). Done
   2026-12-18; the measured hinge and the 0-90 deg limit are in the shared
   model (8a, above), ahead of the code in 3.
3. Code: the shared gripper factory (5), `stop_after` (2), the speed scale
   (3), the door's close width (4), the end at home (19); unit tests. The new
   home and rest pose (20) in the real arm's configs. Done 2026-12-18:
   `src/hardware/gripper.build_gripper` (omts_app, and through
   `open_door_bt.build_door_gripper` the door tools, which also exclude the
   fingers' contact with `printer/crank_handle` when they close inside the
   bar); `RobotConfig.speed_scale` (the arm's application velocity and
   acceleration limits times it, as per-segment `joint_limits` on every
   `move_robot` of the Robot adapter; 0.25 in `app_config_real.yaml`;
   `open_door_bt --speed_scale`); `door.close_width_m` and
   `door.home_joint_configuration` (optional); `build_open_door_tree(...,
   stop_after=)` and `open_door_bt --stop_after=locate|approach`; `home` is
   joint1 -1.5708 (the old one kept as `front`) and the module's `rest_pose`
   `-1.5708 0 0 0 0 0 0`, regenerated into `rebot_module_config.textproto`.
   The door section of `app_config_real.yaml` (with 10 mm, `home` and the
   look poses) comes with step 4.
4. Model and config: the measured door, the 0-90 deg hinge (11, 16), target
   90 with no fallbacks (1), the real-cell Gazebo layout (15), look poses
   solved offline (12), a `door:` section in `app_config_real.yaml`.
5. Gazebo: `demo_open_door.sh` to 90 deg in the new layout, and each
   `stop_after` point (14).
6. Hardware, with the user at the e-stop: 8b to 8g, plan notes after each.
7. The PR, once 8f works (18).
