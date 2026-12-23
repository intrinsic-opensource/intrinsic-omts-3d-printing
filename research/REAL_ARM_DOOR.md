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
(a local file, not published, model values from the Core One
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
edge and in the glass's plane (a local file, not published): B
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

Solved offline 2026-12-18 (a scratch solver over the research/tools `kin` and
`cell` models: the printer at its tape pose, its safe-box walls, front dial,
mockup heatbed and the closed door's boxes; incidence near 25 deg, the whole
marker at least 40 px inside the image, the lines of sight clear of the handle,
the arm 4 cm or more from every box, joints 0.15 rad from their limits; many
random seeds). One set of joints serves both cameras, the real D415 and the
sim's Orbbec, so `app_config.yaml` (sim, real_cell layout) and
`app_config_real.yaml` share them:

| Pose | Joints (rad) | D415: distance, incidence, marker side | Orbbec | Arm to boxes | Printer 3 cm, 3 deg off |
| :--- | :--- | :--- | :--- | :--- | :--- |
| look | 0.6554 0.1284 1.5244 -1.1573 0.9682 -0.3725 | 0.30 m, 25 deg, 220 px | 0.27 m, 25 deg | 17 cm | 15..38 deg, whole marker in both images |
| F1 | -1.8515 0.7789 1.2134 -0.5350 -1.3447 -0.2298 | 0.21 m, 33 deg, 314 px | 0.18 m, 31 deg | 7 cm | loses a corner at some offsets |
| F2 | 0.2708 0.1000 1.1211 -0.6646 0.9554 1.4200 | 0.30 m, 24 deg, 224 px | 0.27 m, 26 deg | 13 cm | loses a corner at some offsets |

The look pose reaches back over the base (joint1 +0.66, the elbow folded) and
is the closest of the three to the grasp (0.97 rad on the largest joint; the
grasp is about -0.30 0.40 1.12 -0.72 0.01 0). F1 is near home in joint1.
The Orbbec's optical frame is its camera object frame: Gazebo cameras look
along the sensor's +x, and the sensor's rpy (90, -90, 0) turns that onto the
object's +z, the tool axis, as the mount's comment says.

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

## Gazebo pass (work order 5, 2026-12-18): blocked at first, then passed

Deployed with `demo_open_door.sh` (layout real_cell, mockup bed, safe box,
passive hinge, door closed); the deploy and the simulation reset pass. Logs:
a local file, not published.

- **No `gz` CLI here.** The realtime node has none, the Gazebo pod is distroless
  (no shell, no gz), and the GPU node was unreachable. `open_door_bt` then
  refuses (exit 4: Gazebo's door angle unreadable), `sync_door` cannot run and
  the script cannot check Gazebo's door. Workaround used: `open_door_bt
  --door_is_closed` right after the reset (the reset closes Gazebo's door).
  Fix: install Gazebo's CLI (sudo; the user's step).
- **`--stop_after=locate` passes:** look pose, marker found with the sim
  Orbbec, printer pose written, arc frames, home (`park_left`), all planned
  and executed.
- **`--stop_after=approach` and the full run fail** at "Door: move to the
  grasp (LINEAR)": `move_robot` 10402, FinePathIK "without excessive change in
  joint config", 1.13 rad (tolerance 0.785). The pre-grasp (ANY) ended at
  `[-1.20, 0.37, 1.14, -0.77, -0.89, 0]`; FinePathIK's IK for the same pose
  was `[-0.07, 0.37, 1.14, -0.77, 0.24, 0]`. Both give the same tool pose
  (0.2 mm): joint1 and joint5 trade off (joint1 - joint5 constant) over 1.5
  rad with joints 2-4 nearly still.
- **Why (kin model):** at the grasp joint5's axis is vertical and passes
  1.3 cm from joint1's axis: the arm is folded so far (elbow 0.20 m behind the
  base) that the wrist is right above the base. Collinear joint1 and joint5
  axes are a true singularity (the near-null joint motion is joint1 and
  joint5 together, 0.71/0.71); it happens wherever the grip is a wrist length
  (about 0.20 m, joint5 axis to the grip) from the base axis, horizontally.
  The closed grip is 0.21-0.23 m out, and the door's arc crosses that radius
  again near 40 deg (the wrist again 1.3 cm off the base axis). Near the
  singularity a pose tolerance of a millimetre spans more than a radian of
  joint1 and joint5, so the pre-grasp (ANY) stops on one solution and
  FinePathIK, solving the exact pose, finds another.
- **Offline:** the smallest singular value of the arm's Jacobian along the
  RADIAL path (the joint5 ~ 0 branch) is 0.009 at the grasp and 0.008 at
  40 deg (0.10-0.14 at 60-90 deg). Other approaches lose reach: RADIAL from 80
  other origins within 0.4 m of the base (0.1 m grid) and FIXED_AZIMUTH at 0,
  -20 and -35 deg. Pitching the approach does not help (+-10 deg: 0.006;
  15 deg or more: unreachable), nor would a roll (joint6). Moving the
  printer by up to 0.15 m away and 0.10 m sideways keeps the arc crossing the
  singular radius (best 0.045; several placements unreachable): the hinge
  would have to stand more than about 0.7 m from the base axis (radius
  0.46 m plus 0.25 m) for the whole arc to stay outside it, against the part
  grasp's shoulder torque, which set the placement.
- **Decided (2026-12-18): option A.** The approach to the grasp is one
  blended JOINT move through the grasp frame backed off 45, 30 and 15 mm
  along the tool's Z, then the grasp (`open_door.build_approach_task`,
  `APPROACH_STEP_M` 15 mm; `Robot.build_move_blended_cartesian_task` takes
  `target_frame_offsets`); the back-off from the grasp (`stop_after=approach`
  and "no swing plannable") is the same points in reverse. The back-offs
  after a swing stay relative LINEAR moves. (The offline numbers above put
  the tool 15 mm short of the grip; the skill puts it 15 mm beyond, so they
  are approximate.)
- **Home and look moves with motion type ANY.** With A, the approach stop
  point then failed on the move home from the pre-grasp: "Unable to plan
  joint interpolation path ... Path is not fulfilling path constraints" (the
  4 ms failure of decision 20). Every joint move of the Robot adapter was
  motion type JOINT, one straight path in joint space, collision checked but
  never routed around anything. `build_move_joint_task` takes `motion_type`
  now (default JOINT, the other cells unchanged); the door tree's look and
  home moves use ANY.
- **Gazebo, with A and ANY** (`open_door_bt --door_is_closed`, no gz CLI):
  `--stop_after=approach` passes (look, locate, pre-grasp, approach, back-off,
  home: exit 0). The full run swings to 90 deg (the belief door written at
  90) and then fails at the retreat: its start is in collision, "gripper.
  gripper_left" with "printer.door_link" (5 contacts).
- **Why (first read, partly wrong): the release opens the fingers into the
  handle's rail.** With only the finger boxes checked at the arm's final tool
  pose and the door at 90 deg: the fingers closed on the bar are clear; at 90
  deg the jaws open along the door, toward the handle's slanted rail
  (`handle_slope_c`) and lip (`handle_lip_c`), and the left finger first
  touches them at an opening of about 88-90 mm. The simulated gripper opens
  fully (about 102 mm): 3.5 mm into the rail, 1.2 mm into the lip.
- **Done: the door's own open width, 50 mm** (`door.open_width_m`, both door
  sections): before the approach and at every release. The real jaws open to
  it (`icon_jaws`). The sim's pinch gripper only grasps or releases, so it
  still opens fully, in Gazebo too, and the tree then writes 50 mm into the
  belief fingers (`BeliefOpenWidthGripper`, the user's choice): only the
  plans see the narrower jaws, and the sim does not model the fingers'
  contact with the rail.
- **Gazebo, full run with the 50 mm release** (`full_90_release50.log`): the
  swing reaches 90 deg (belief door 90); the retreat fails at the same arm
  pose with 10201, now `gripper.gripper_end` against `printer.door_link` (3
  collisions). The planner had named only the first entity before.
- **Why (corrected): the gripper's body meets the stock handle's rail at the
  end of the swing.** The body (`gripper_end`, the same in its visual and
  collision meshes) has the jaws' slide rail, 184 mm wide (+-92 mm) along the
  jaw axis, 73-110 mm behind the fingertips. Over the swing the tool turns
  about 184 deg about the bar relative to the door (RADIAL: the grip's
  azimuth goes from 18 to 111 deg while the door turns -90), which brings the
  jaw axis, and that rail, along the door. With the tool pose matching each
  door angle (closed jaws), the body's gap to the door's boxes:

  | Door (deg) | 0-40 | 45 | 50 | 55 | 60 | 65 | 70 | 75 | 80 | 85 | 90 |
  | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
  | Gap (mm) | ~70 | 67 | 54 | 44 | 34 | 25 | 17.6 | 10.0 | 2.8 | in, 2.4 | in, 5.9 |

  At 85 deg the body is 2.4 mm into the rail and 2.3 mm into the pane; at 90,
  5.9 mm into the rail, 0.9 mm into its fill, touching the lip. The 60 deg
  fallback is clear by 34 mm. The swing is planned against the door as it was
  before it (closed), so no plan sees this; Gazebo executed it (the body
  pushed the rail). A grip 10 mm shallower leaves 0.2 mm at 90 deg, 15 mm
  shallower 4.8 mm, with the bar then at the fingertips. Fingers open to 50 mm
  are clear at every angle. This is the real gripper's geometry: the real arm
  would push its gripper's body into the stock handle near the end of a 90 deg
  swing. Figures (the earlier, finger-only read):
  a local file, not published (`door_collision_90`, `singularity`,
  `singularity_animation.html`). Scripts: scratchpad `swing_body.py`,
  `swing_shift.py`.
- **Decided (2026-12-21): the gripper square to the door at 90 deg.** The
  door must reach 90 deg to stay open, so a lower target is out. The planner
  cannot avoid the rail itself: the swing's waypoints are full poses (no
  orientation freedom) and it is checked against the closed door. Offline,
  for every approach direction at 0, 45, 75 and 90 deg: closed, the bar is
  reachable only from the front (within about +-30 deg of square to the
  door); from about 45 deg only from behind the door's plane; at 90 deg
  square from behind is reachable and clear (RADIAL ends 21 deg past it). No
  radial origin does it (12 tried: those that end square lose reach at 25-75
  deg), so the arc skill got an end angle:
  `orientation.end_angle_to_radius_deg` (RADIAL only), the tool's azimuth
  relative to the part's radius (pivot out to the grip) where the grip's
  turn on the part ends; past it the tool turns with the part. First
  committed as a turn cap counted from the grasp (162 deg), which inherits
  placement errors: with the printer 3 cm off sideways and 3 deg turned the
  grasp is 36 deg off square and the swing ended 18 deg past square, the
  body 2.4 mm into the handle again. Now set by the door alone:
  `door.end_angle_to_radius_deg: -87` in both door sections (square to the
  door from behind its plane: 90 deg clockwise of the hinge-to-bar line,
  less the bar's 24 mm offset from the door, 2.96 deg). With the skill's own
  frames: nominal, the tool ends at azimuth 89.7 deg (square: 90), every
  waypoint reachable, the body at least 29.8 mm clear (uncapped: hits from
  82.5 deg); with the printer 3 cm and 3 deg off (8 corners) it ends within
  0.04 deg of square, the body at least 29.2 mm clear (isolated single
  waypoints the offline IK misses, fewer with more attempts). Scripts:
  scratchpad `orient_sweep.py`, `origin_sweep.py`, `clamp_sweep.py`,
  `cap_check.py`, `offset_rel.py`, `offset_abs.py`, `end_check.py`; figure
  a local file, not published.
- **Square grasp: explored and discarded (2026-12-21).** The grasp is 17.7
  deg off square (RADIAL from the base axis). Exactly square is reachable
  and twice as far from the singularity at the grasp (sigma 0.059 against
  0.030), but its only arm pose (joint5 about -1.2) cannot follow the swing:
  a 2.9 rad reconfiguration within the first 5 deg, whatever the aim
  profile. The singularity near 40 deg of swing (the wrist over the base
  axis when the bar is about 0.20 m out) is crossed by every aim with a
  level gripper (best sigma about 0.01; RADIAL 0.001, with a 1.34 rad wrist
  step at 37.5 deg, which Gazebo executed); a grasp about 10 deg from square
  with a tuned aim profile crosses it with wrist steps under 0.35 rad, but
  that profile is placement-specific. Revisit only if the real arm's wrist
  flip near 40 deg is a problem. Scripts: `profiles.py`, `dp_profile.py`,
  `beam.py`, `family_track.py`.
- **Gazebo, full run with the cap** (`full_90_cap162.log`, redeployed for
  the skill): the whole tree succeeds: locate, approach, close, swing to 90
  deg, release (50 mm in the belief), retreat and home; belief door 90.
  With the `gz` CLI installed (gz-jetty, 2026-12-21), Gazebo's door reads
  89.65 deg after the run, and the printer did not move (0.0 mm).
- **Still open:** the swing is checked against the moving door only offline
  (the planner sees the closed door).

## Real arm (2026-12-21): 8c, 8e and 8f pass

The real solution (`--//:rebot_hardware=real --//:camera=realsense
--//:realsense_driver`, mockup bed, safe box, door closed), `open_door_bt
--config=configs/rebot/app_config_real.yaml --door_is_closed --allow_real`,
speed scale 0.25. Logs and 20 Hz joint/torque traces (ICON's
`torque_sensed`): a local file, not published. Before the deploy joint1
read -1.5455 at rest (rest pose -1.5708, inside the 0.15 envelope). Gazebo
first, with `end_angle_to_radius_deg` -87: the whole tree passes, Gazebo's
door at 89.66 deg.

- **8c, locate (two runs):** the printer 8.5 and 8.7 mm closer to the robot
  than the tape pose (root x), y within 0.5 mm, yaw within 0.2 deg; the runs
  agree to 0.6 mm and 0.2 deg. 8d was skipped.
- **8e, 12 deg:** passes. The door opened 12 deg, the magnet shut it after
  the release; the bar did not slip. Closing on the bar loaded joint1 by 1.2
  N·m and joint5 by 1.0 N·m (the bar off-centre between the fingers; the
  bar's wide face was towards the robot); at 12 deg the door held about
  2 N·m on joint2 (5-7 N at the bar), gone on release. The owner saw the arm
  flex by about the 10 mm x offset; the joints' compliance took it.
  joint1/joint5 zigzag near the grasp (the wrist over the base axis).
- **8f, 90 deg:** run 1 refused: `preplan_motion` found no IK for one
  waypoint (planner log "IK reached max attempts"); offline at the located
  pose the 5 deg waypoint has no IK even with 300 attempts, at the tape pose
  all do. The tree released, backed off and went home. Run 2 (the same
  request) planned and swung, but the handle came off the door about 10 s
  into the pull (the jaws closed from 16 to 10 mm, their reading flipped).
- **The marker moved 8.5 mm in the real config:** `app_config_real.yaml`'s
  marker y 0.2457 -> 0.2542 (towards the front), so the located printer
  lands on the tape pose. The cause is not known (the plate's place, the
  printed marker's size, the camera's mount); measured from `look_joints`
  only.
- **8f with the marker moved (runs 3 and 6 of the six 90 deg runs pass):** the whole tree,
  the door at its 90 deg stop and staying there; the grip holds (16 mm on the
  bar throughout). Gripping: joint1 within 1.7 N·m, joint5 within 1.2,
  joint6 under 0.4; joint2/3 up to 12/10 N·m, gravity at the stretched end
  pose (the same after release). The wrist flip near 40 deg ran at under
  0.27 rad/s. After the handle was put back the locate reads 1-2 mm in x but
  5.6 mm in y and 1.2 deg in yaw from the tape, steady over runs 3 to 6: the
  handle's plate is probably not where it was.
- **ICON shut down twice on the jaws' close (runs 4 and 5):** after a long grip and release the jaws stop 0.6 mm short of
  their 50 mm setpoint (49.4 mm by ICON's map, load -9 to -15, 47.5 mm by
  caliper: the map overstates above 40 mm, `b601_rs_claws.local.cfg`), and
  stay there. The next close (`move_gripper_joints`, planned from the belief
  = the sensed width) then runs 0.15% over the jaws' velocity limit
  (8.957 against 8.944 mm/s per finger); ICON's move checker fails it, the
  jaws' safety action fails the same check, and ICON's main loop shuts down
  (`Safety Action for one or more Parts failed`; the arm module deactivated,
  the arm held at the grasp). Recovery: `inctl icon clear-faults` (twice),
  `inctl icon enable`, `sync_joints_from_icon --write`, then the tree's own
  back-off from the grasp and home (`move_to_joint home` refuses: its straight
  joint path goes through the handle). Moving the jaws 40 then 50 mm with
  `ai.omts.open_icon_jaws` (now `ai.omts.move_icon_jaws`) clears the stall (50.04 mm, load about 0); it
  comes back after each long grip (run 6 ended at 49.6 mm, loaded).
  **Workaround:** cycle the jaws (40 mm, then 50 mm) before each run.
  **To do (code), done 2026-12-22 (`ai.omts.move_icon_jaws` for every jaw
  move, `REAL_ARM_DOOR_CLOSE.md`):** close the door's jaws from ICON's
  setpoint, as `open_icon_jaws` opens them (`IconJawsGripper.build_close_task` uses
  `move_gripper_joints`, planned from the belief), or set the belief fingers
  to the setpoint rather than the sensed width after an open; and plan the
  jaws a few percent under ICON's limit, which today equals the world's
  system limit (`rebot_gripper_limits.updates.pbtxt`), so rounding alone can
  break it.
- **8f at twice the speed (`--speed_scale 0.5`, two runs, both pass):** the
  whole tree in 59-60 s against 99 s at 0.25, the bar gripped 20-23 s, joint
  speeds up to 0.43 rad/s; the door at its 90 deg stop. The loads barely
  change: joint1 within 2.0 N·m and joint5 within 1.5 while gripping (0.5
  N·m more than at 0.25), joint2/3 about the same (gravity). Both times the
  jaws opened to 50.0 mm after the release with no load: no stall after the
  shorter grip (two runs; the jaws are still checked before each run).
- **Also to do:** the swing's first waypoints near the grasp are marginal for
  IK at some placements (5 deg, above): tune the start of the arc or raise
  the planner's IK attempts; the arc's start in the wrist-over-base
  singularity zigzags joint1/joint5.

## Real arm (2026-12-21, later): the part with the door open

8g's second half, on the same deployment as the door runs: with the door at
its stop (opened by the tree, left open), `omts_app
--config=configs/rebot/app_config_real.yaml --num_cycles=1` picks the cube
from the bed and drops it in the air in front of the printer. The door tree
and the pick are two runs one after the other, not yet one tree.

- **The deployment:** the door deploy plus `--//:perception_models` (the
  pose estimator's pod crash-looped without them) and `--//:test_parts` (the
  cube's scene object, `ai.intrinsic.test_cuboid_40x40x40`). On a real
  deployment `control_door` will not write the belief door, so after a
  redeploy the belief door is set open with the world API (printer joints
  `[0, 0]`); the planner needs it.
- **The cycle (config):** `vision` is the D415 with the cube's estimator
  (`infeed_mode: perception`, registration with the prompt "black cube");
  `cycle.stop_after: "load"` ends it at the release; the new
  `cycle.home_joint_configuration: "home"` adds a move home (`ANY`) at the
  end of each cycle. Sequence: register, view, close (clear view), capture,
  estimate and set the grasp frames at view, open to 70 mm, pre-grasp, grasp
  (tilt 55), close, lift, A, release, back out, home.
- **A in the air (`configs/rebot/real_arm/a_frames.updates.pbtxt`):** the
  part's release point 68 mm in front of the printer's face and 236 mm from
  the open door, the approach 60 deg from vertical; `machine_approach` and
  `pre_place_vise` 0.1 m apart above `place_vise`, all three reachable with
  0.64 / 0.41 / 0.34 rad from the joint limits (`kin.py`). The jaws open
  there and the cube drops to the table.
- **The dry run (`--simulation_mode=fast_preview`):**
  `ai.omts.register_pose_estimator` refuses previews (it changes the
  cluster), and the preview's estimate is empty, so the grasp was previewed
  from the cube's belief pose (the real estimate) with a scratch copy of the
  config in `known_pose`. At tilt 75 every IK solution of the grasp put
  `gripper_end` into the printer's `base_link`: the safe box's floor is at
  z 100 mm and the D415 puts the cube's bottom near 89 mm from `view`. At
  tilt 55 (as in the hand-run cycles of 2026-12-18) the whole cycle plans;
  the config now says 55. A preview on the real deployment leaves its end
  state in the belief world: the cube was put back and the joints synced
  (`sync_joints_from_icon --write`) after each.
- **Run 1, moving home during the estimate: refused.** The first version ran
  the estimate in a `bt.Parallel` with a move home. `plan_cuboid_grasp`
  composes the estimate (camera frame) with the camera's pose when it runs,
  not at the capture, so the cube came out 95 mm low (z 0.014 m) and
  `min_safe_z` refused it three times (the perception Retry: three captures).
  The option was removed; the arm holds `view` until the grasp frames are
  set (about 12 s). To move during the estimate, the skill would need the
  capture's camera pose (`CaptureData.world_t_camera`) passed in.
- **Run 2, the jaws stalled opening: failed at the open.** Capture, estimate
  and frames worked; the open from 35.8 mm stopped at 59.8 mm (ICON's width)
  at about -25 load, the claw motor's 0.5 N·m cap, and ICON kept pushing
  until the jaws were moved to 55 mm. A step probe opened them freely to 63
  mm and stalled at 65.5. A scratch slow-open script then drove them nearly
  closed (a units mistake in the script: goal widths 1000 times too small),
  and the skill's re-open stalled at 15 mm. With the solution stopped, the
  arm powered and `chain_cli probe`'s torque-off sent, every joint moved
  freely by hand but the claw resisted strongly; a power cycle cleared it.
  `chain_cli monitor` then: claw motor 37 deg C, no faults. ICON read 15 mm
  just before the stop, `chain_cli probe` 4.043 rad (about 72 mm on the
  width line) two minutes later with nothing commanding: unexplained; the
  likeliest reading is that the claw motor kept driving on its own after
  ICON exited.
- **The claw's width line reads high above 40 mm** (fitted over 0-40 mm,
  `b601_rs_claws.local.cfg`): ICON 79.05 mm at 4.411 rad against 76 mm by
  caliper, so ICON's 70 mm open is about 66-67 mm.
- **Restart:** `inctl solution stop`, then the same deploy command. ICON
  came up enabled (no fault to clear); joints synced, belief door set open.
  A jaw cycle 70 / 50 / 70 mm with `open_icon_jaws` passed with low load.
- **Run 3: passes.** "Execution successful", no faults, 97 s: 21 s
  registration at rest, view at 34 s, grasp at 58 s (the jaws held 39.4 mm:
  the cube in them), release at A at 78 s (the jaws opened to 70.2 mm
  cleanly), home at 95 s. The cube dropped onto the table in front of the
  printer. Loads: joint2 peaked at 11.4 N·m at the grasp (10.4-11 for about
  6-8 s), 4-9 while carrying; joint3 up to 9; the rest under 3. Torques in
  a local file, not published.
- **Run 4, the pick again: passes.** 79 s, no faults (the cube already
  registered, so the start is shorter); joint2 peaked at 11.35 N·m, over 10
  for about 5 s; the jaws held 39.6 mm and opened cleanly at A.
- **The door, then the pick, one after the other: passes twice.** A script
  runs home, the door tree (`open_door_bt --door_is_closed --allow_real
  --speed_scale 0.5`), then `omts_app` as above, stopping at the first
  failed step. Both times the door reached its stop and the cube dropped on
  the table.
  - First, with a jaw cycle (40, then 50 mm) before the door and again
    between the door and the pick: door 57 s, pick 75 s. The arm stood still
    about 25 s between the two: each jaw step was its own process
    (connect, build, one-node tree), about 7 s for under 2 s of motion.
  - Second, with no jaw steps (the door tree opens the jaws itself, with
    `open_icon_jaws` from ICON's setpoint): door 58 s, pick 74 s, 2 min 22 s
    from home to home; about 5 s between the two (`omts_app` starting and
    the registration). After the door's grip the jaws came back at 50.0 mm
    with no load, as in every run at speed scale 0.5 (four now), so the jaw
    cycle is dropped at that speed.
  - Loads over a sequence: joint2 peaked at 12.3-13.0 N·m (door pull and
    grasp), over 10 N·m for 12-13 s in all; joint3 up to 10; the rest under
    3.5. Within the RS06's stall ratings (11 N·m 200 s, 17 N·m 15 s), but they
    add up over repeated cycles.
  - Between sequences the door is closed by hand with the arm turned away
    from the printer: joint1 -2.356, the other joints at home (toward 0
    faces the printer).
- **To do:** the jaw skill should back off to the sensed width when the jaws
  do not reach the target (today ICON keeps pushing at the cap), next to the
  close-from-setpoint fix above; the capture's camera pose into
  `plan_cuboid_grasp` if the arm is to go home during the estimate; 8g as one
  tree (door, then the part).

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
   solved offline (12), a `door:` section in `app_config_real.yaml`. Done
   2026-12-18: the measured door and hinge (8a); `--//models/printer:layout=
   real_cell` (`configs/rebot/printer_real_cell.updates.pbtxt`: the printer
   reparented to `rebot_ground` at its tape pose, the part on the mockup bed;
   with it the real arm's `named_configurations`, so `home` is turned left in
   the sim too; `apply_scene_updates` counts it as a layout); the look poses
   (8b); the sim door section (`app_config.yaml`) retargeted to the real_cell
   layout, ending at `park_left` (the real home's pose, under the sim model's
   name); `app_config_real.yaml`'s `door:` section, which differs from the
   sim's only in `camera_name: realsense_camera`, `fallback_deg: []`,
   `close_width_m: 0.010` and `home_joint_configuration: home`
   (`test_open_door_behavior` holds it to that); `demo_open_door.sh` deploys
   the real_cell layout (with `bed=mockup`, `collision=safe_box`) and takes
   `STOP_AFTER`.
5. Gazebo: `demo_open_door.sh` to 90 deg in the new layout, and each
   `stop_after` point (14). In progress 2026-12-18 ("Gazebo pass", above):
   locate and approach pass (option A, ANY home); the full tree to 90 deg
   passes (2026-12-21) with the gripper ending square to the door
   (`end_angle_to_radius_deg`) and a 50 mm release; Gazebo's door at 89.65
   deg.
6. Hardware, with the user at the e-stop: 8b to 8g, plan notes after each.
   2026-12-21 ("Real arm", above): 8c, 8e and 8f pass (8d skipped); the
   door opens to its 90 deg stop, also at speed scale 0.5. Open: the jaws' stall after a grip
   (workaround: cycle them before each run; code to do). 2026-12-21, later
   ("the part with the door open", above): with the door open, the cube
   picked from the bed and dropped at A in the air, then home; then the door
   and the pick one after the other, twice (2 min 22 s, about 5 s between
   them). Still two runs, not one tree.
7. The PR, once 8f works (18).
