# Review of `sim_changes.md` against the code (design D)

Written 2026-12-07. Nothing in the repo's source tree was edited, nothing was
committed, no simulator, deployment or robot motion was run. Companion file:
`sim_patch_D.diff` (unified diff against the working tree, NOT applied;
`git apply --check` passes).

Tags: **[RUN]** I ran it here (python3, hermetic, on a scratch copy of the
files; the unit tests that import only `absl`/`numpy`/`yaml`); **[CAD]** from
`cad/D_final/out/*.stl|json`; **[READ]** read from code or docs; **[UNVERIFIED]**
not run. The STEP is the original Core One, so every door number is
**unverified on the Core One+ (Gen 2)**.

What I could and could not run: `tests/unit/test_door_model.py` (30 tests) and
`test_arc_frames_math.py` (17) run without Bazel, and I ran them on the patched
copy (31 and 17 pass). `test_open_door_behavior`, `test_detect_aruco_markers`
and `test_door_tools` import `intrinsic.*` / `cv2`, which are not installed
here: **not run** (the one assertion that must change in the first was edited by
hand; the marker/config consistency it checks I re-ran as a script). No Bazel
build was run.

## 1. Verdict on sim_changes.md

Mostly right on old values and on the design numbers, but **three of its
instructions are wrong or incomplete and would give a wrong simulator if
followed literally**:

1. **Sign error in the hinge-axis frame.** It gives `door_hinge_axis` =
   (0.169554, 0.201724, 0.279). That is `HINGE_IN_PRINTER - pin`. With the door
   closed, door frame equals printer frame shifted by `HINGE_IN_PRINTER`
   (`door.point_in_printer(p, 0) = p + (0.174, 0.205, 0.279)`), so the pin is at
   `HINGE_IN_PRINTER + pin` = **(0.178446, 0.208276, 0.279)**. The arc skill
   takes its pivot from this frame; with the wrong sign the arc radius is 450.6
   mm instead of 459.1 mm and the grip point would be 9 mm off its true circle at
   135 deg [RUN].
2. **Option B ("keep door_link where it is, add only a joint pose") moves the
   closed door.** In this SDF the link pose is the pose at q = 0 (door fully
   open; `test_door_model._door_to_printer` says so, and the pose has yaw
   -pi). Offsetting the axis to the pin without moving the link puts the closed
   door origin at (0.165108, 0.198448) instead of (0.174, 0.205): 8.9 mm and 6.6
   mm off [RUN]. The link pose must become `HINGE_IN_PRINTER + 2 * pin` =
   **(0.182892, 0.211552, 0.279)**, yaw unchanged. Everything door-frame
   (mesh, boxes, frames, D numbers) then stays valid, which was B's point.
   `door.py` needs `point_in_printer` rotating about the pin (as sim_changes says).
3. **The marker plane.** sim_changes puts `MARKERS[1]` and `aruco_1` at y 0.0052
   while `OUTER_FACE_Y` is 0.005. That breaks `test_tile_sits_half_a_millimetre_out_from_the_frame`
   (it asserts the frame is exactly on the pane's outer face, 9 places) and the
   config test (config must equal `door.marker_in_printer` to 1e-9). The 0.2 mm
   sticker is far below the 2..6 mm detection budget. **Use 0.005 everywhere**
   (config marker position [0.084, 0.210, 0.459]).

Also: the D1 box list in sim_changes is not a good hull (section 4); the
statement that the pane/right-wall overlap is "unverified" can now be answered
(section 5); the head's frame boxes at the arm levels are missing.

Old values: all checked against the repo and correct (`HINGE_IN_PRINTER`,
`PANE_EDGE_X -0.354`, `HANDLE_STANDOFF_M 0.10`, `HANDLE_PLANE_Y 0.016`,
`HANDLE_GRIP_Z 0.175`, `HANDLE_BAR_YAW_RAD 1.095`, `HANDLE_GAP_M 0.002`,
`CORNER_RADIUS_M 0.008`, `HANDLE_ARM_DZ_M 0.060` derived, `KNOB_APPROACH_AZ_DEG
-26.3`, `OUTER_FACE_Y 0.0075`, door mass 0.45 / COM / inertia, pane box, mounts,
arms R6 x 110, corner spheres, crank pose, mass 0.1, mu 3.0, crank_pivot damping
0.002 / friction 0, door_hinge friction 0.2 / damping 0.5, marker
[0.084, 0.2125, 0.459]) [READ].

New values re-derived: bar yaw 63.20 deg = 1.1031 rad and radial azimuth
-26.799 deg [RUN] (so -26.8 is right); `HANDLE_ARM_DZ_M` 0.062 but the stage
centre is at 0.061 (stage 0.015 thick: 0.05 + 0.0035 + 0.0075), so the arm and
stage are not at one height (the patch has `HANDLE_STAGE_DZ_M` for the stage).

## 2. Tests that break, and how they are updated (patch)

Run against the unmodified tests with only `door.py` + SDF changed [RUN]:

| Test | Result | Update in the patch |
|---|---|---|
| test_door_model: `test_door_py_matches_the_sdf_kinematics` | fails | `_door_to_printer` now includes the joint pose (p -> R_link(R_q(p - j) + j) + t); link pose checked against `DOOR_LINK_POSE_AT_Q0`; closed origin checked against `HINGE_IN_PRINTER` |
| `test_hinge_axis_frame` | fails (compared the frame to the link pose) | frame == `HINGE_AXIS_IN_PRINTER`, and the image of the joint position under the SDF kinematics is the frame at q = 0, 1, pi (this would have caught the sign error) |
| `test_pane_closes_the_front_at_the_upper_limit` | fails by float rounding: pane inner face y 2.0 is exactly 1.0 mm behind the bezel box front (the old test allowed < 1 mm; old overlap 0.5 mm) | tolerance 0.0015 |
| `test_corners_cap_the_bar`, `test_arms_run_from_the_mounts_to_the_corners`, `test_open_gripper_body_fits_between_the_corners` | fail (spheres, cylinders, mounts are gone) | rewritten for stages (box z 0.015, dz 0.061, gap 0.0035 exact), arms (0.020 x 0.013, dz 0.062, spine to stage frame), room to the gripper body >= 40.7 + 9 mm (stage 12.8 mm, arm 14.8 mm) |
| `test_handle_visuals_match_collisions` | fails (6 -> 16 `handle_*` parts) | count 16, same pose/geometry/one colour rule |
| `test_handle_stays_below_the_door_mesh_top` | fails: the blade envelope reaches z 0.2665, above the door mesh (0.248) | replaced by "below the printer's top" (base_link boxes top 0.554 - 0.279 = 0.275; margin 8.5 mm) |
| `test_pane_is_never_between_the_robot_base_and_the_bar` | would be silently wrong (it rotates about door_link's pose) | rotates about the pin; I also ran it by hand: no crossing at any 0.5 deg step |
| new `test_flange_is_the_cad_strip` | | flange tip y 23.44, 18.4 mm proud, 1 mm sheet |
| test_arc_frames_math: 5 of 17 (`test_grip_point_follows_the_door`, radial, fixed azimuth, pitch, every-theta) | fail: pivot built from `HINGE_IN_PRINTER`, grip from `KNOB_POS` relative to it | pivot = `HINGE_AXIS_IN_PRINTER`; grip start = `knob_in_printer(0)` through the printer frame. All 17 then pass: **`arc_math.py` itself needs no change** |
| test_open_door_behavior | not run: line 297 `pose.position.y == 0.2125` -> 0.21; `test_rebot_values_match_the_door_model` needs the config edit (re-ran as a script: match to 1e-9) | in the patch |
| `test_door_tools`, `test_sync_door` | use only `door.Q_*` and marker_in_printer: expected unaffected [UNVERIFIED] | none |
| `test_detect_aruco_markers` | not run (cv2). Its tolerances at the handle are 2 mm (noise free) and 10 mm; the grip point moves 364.1 -> 366.6 mm from the marker (+0.7 %) | none expected [UNVERIFIED] |

`bazel test //tests/unit:test_door_model` expects **31 tests** after the patch
(30 before), `test_arc_frames_math` 17. `test_world_configs` is untouched (no
pbtxt changes).

## 3. Consequences for the robot's behaviour (repo's own math, [RUN])

Door-test layout (printer (0.80, -0.0064), yaw 90 deg), `arc_math.arc_frames`,
135 deg in 45 waypoints:

| | old sim | D, pivot at the real pin | D, pivot left at the origin (inconsistent) |
|---|---|---|---|
| grip point (door frame, mm) | (-454, 16, 175) | (-454, 28, 146) | same |
| **arc radius** | 454.28 mm | **459.11 mm** (+4.8) | 454.86 |
| grip start, world | (0.579, -0.286, 0.454) | (0.567, -0.286, 0.425) | same |
| tool azimuth at 0 deg / 135 deg | -26.32 / 60.29 | **-26.80 / 60.98** | -26.80 / 59.98 |
| largest azimuth step (3 deg steps) | 8.25 deg at 72 | **8.74 deg at 69** (limit 45) | 8.33 |
| min distance grip - base axis | 0.164 m at 72.5 deg | **0.157 m at 70.5 deg** | |
| distance to base at 135 / 145 deg | 0.576 / 0.650 | **0.587 / 0.661** (+11 mm) | |
| grip z in the world | 0.454 | 0.425 (-29 mm) | |

* `MAX_STEP_DEG` 10: 135 deg needs >= 14 waypoints (13 gives 10.4). The config's
  45 (3 deg) is fine; the held grip leaves the arc by 0.16 mm per step (1.75 mm
  at 10 deg steps, 459 mm radius). Worst azimuth step with 14 waypoints: 27.1
  deg (< 45); 130 deg in 13: 26.5.
* **Pre-grasp and retreat** are the grip point backed off 60 mm along the
  approach (tool origin 45 mm before the bar axis, `GRIP_DEPTH_M` 0.015
  unchanged): pregrasp (0.5268, -0.2661, 0.425), grasp (0.5804, -0.2932, 0.425),
  last waypoint (0.2923, 0.5268, 0.425), retreat (0.2632, 0.4744, 0.425); the
  retreat is exactly 45 mm behind the last waypoint, so the tree's "relative
  move along tool -Z" retreat is unchanged.
* **Tool orientation**: level, no roll, radial from the base: unchanged logic.
  `KNOB_APPROACH_AZ_DEG` -26.3 -> -26.8; rest yaw 1.1031 rad is within 0.003 deg
  of the radial azimuth minus the printer yaw (the old constant was off by 0.94
  deg, within the 1 deg the test allows).
* **The pin and the arc must be fixed together.** Moving the grip with the
  circle's centre left at the origin (or the SDF joint axis and the
  `door_hinge_axis` frame disagreeing) puts the bar 10.2 mm (135 deg) off the
  arc the tool follows; the sim has no flexure to absorb it. The patch changes
  the joint pose, the link pose, the frame and `point_in_printer` together.
* **Reach** (arm IK): not computed; the arm's reach ended near 145 deg with the
  old numbers; the end point is 11 mm farther and 29 mm lower now.
  [UNVERIFIED] Run the 135 deg swing in the simulator before accepting it.
* **Marker**: plane y 5.0 instead of 7.5, i.e. 2.5 mm farther from the robot
  (root +x with printer yaw 90). The look poses are unchanged (incidence moves
  < 0.4 deg). D1's outrigger (x >= -314, jack bosses to y 25.5 at x -264..-246)
  is 102 mm outboard of the tile (x -143.5..-36.5): it cannot occlude an oblique
  view at any incidence below ~75 deg. The detected printer pose is only right
  if the SDF tile, the frame, `door.py` and the config move together (2.5 mm of
  printer-y error otherwise).
* **Reachable with the open gripper (my box model of the sim gripper: the same
  body box and 19 finger boxes per finger that `check_D.py` uses, vs the
  patch's collision boxes; sampled at 2 mm, so 0.5 mm resolution)**:

| deg | head | mount | door (pane, flange, bend) | frame boxes |
|---|---|---|---|---|
| 0 (grasp) | 7.0 | 6.9 | 16.7 | 12.7 (old model: 7.5) |
| 30 | 38.1 | 39.2 | 38.1 | 211 |
| 90 | 44.2 | 47.4 | 42.6 | 404 |
| 120 | 40.0 | 21.6 | 17.2 | 352 |
| 125 | 34.4 | 15.1 | 10.3 | 345 |
| 130 | 27.8 | 10.1 | 5.1 | 337 |
| 135 | 21.4 | 6.9 | **2.1** | 328 |

  (mm.) `check_D.txt` on the real CAD gives head 8.6 / 38.0 / 21.4, mount 14.0 /
  2.1, door 16.7 / 3.6 at 0 / 135 deg: my boxes reproduce the head and door
  numbers and are a little more conservative on the mount. The old model gives
  door 9.9 mm at 135 deg (the repo says 8.1). **So moving the bar out to y 28
  costs about 8 mm of swing clearance at 135 deg.** Lateral sensitivity at the
  grasp (toward the spine = +): lat +5 -> head 2.0, +10 -> 0.0; lat -4 -> head
  11.0 but door 1.1 mm at 130 deg and 0.0 at 135; dz +-12 -> head 2.8 (as the
  CAD says). The pre-grasp is clear (>= 31 mm at 60 mm back-off, head 9 mm at 20
  mm back-off).
  Consequence: the sim's own detection error (< 2 mm, HANDOFF 5f.5) is inside
  the window, but **135 deg is on the edge (2 mm to the door)**; 130 deg gives
  5 mm (4 mm of lateral error tolerated on the door side).

### Collision boxes for the planner and Gazebo

Checked by sampling the STLs of `cad/D_final/out` against the proposed boxes
(fraction of the part's surface outside the union, 0.5 mm tolerance):

| Part | sim_changes boxes | patch boxes |
|---|---|---|
| D1 mount | 5.2 % outside: no box for the floor link (x -333.5..-325, y 6..10.5), and the outrigger box is y 9.5..25.5 although the plate is y 9.5..14.5 (bosses y 15..25.5 only at z 60.5..94 and 188.5..222, x -264..-246) | 1.1 % outside (cones, 2 mm). Rail, floor link, interface block, plate y 9.5..14.5 x -314.3..-246, two bosses 18 x 11 x 33.5 |
| D3 head | 4.6 % outside: the stage frame at the arm levels (x -480.5..-426.5, y 26..48, z 201.5..214.5 and 77.5..90.5) has no box | 0 %: adds 0.054 x 0.022 x 0.013 frames at z 0.208/0.084 |
| D2 | 0 % | same |
| bar D4 | box 40 x 16 x 100 at yaw 63.2 deg: bbox matches the CAD (x -468.8..-439.2, z 96..196) | same |

Simple equivalents (door_link frame, m): D1 rail 0.0185 x 0.0215 x 0.168 at
(-0.34275, 0.01575, 0.142) (a hull over the V-channel: it overlaps the flange,
same link, harmless); head arms 0.093 x 0.020 x 0.013 at (-0.3795, 0.038,
0.208/0.084); stages 0.022 x 0.031 x 0.015 at (-0.454, 0.0325, 0.207/0.085);
blade envelopes 0.054 x 0.022 x 0.052 at (-0.4535, 0.037, 0.2405/0.0515); spine
0.008 x 0.037 x 0.140 at (-0.329, 0.0295, 0.146). Flange: box 0.0245 x 0.001 x
0.4277 at (-0.34671, 0.01443, 0.0177), yaw 0.7854 (tip y 23.44 checked in the
test); the bend box of sim_changes (y 1..7) is trimmed to y 3..7 (0.003 x 0.004
x 0.461 at (-0.3551, 0.005, 0.0177)) so it does not add a 2 mm overlap with the
frame's bezel box (front at door y 3.0; the real frame front is y -0.30).
The pane box is 0.3603 x 0.003 x 0.4609 at (-0.173453, 0.0035, 0.01769) as in
sim_changes. A stage/arm gap to the rail of 1.5 mm and the bar-to-stage gap of
3.5 mm are preserved; the head stays below the printer's top (8.5 mm).

The head's flexure travel, magnetic seat, retaining cord, cones, jacks' threads
and the DIN 562 nut are not modelled (a rigid head): **the sim cannot show the
design's failure modes**.

### Mass, inertia (door_link 0.76 -> 1.126 kg)

[RUN] About the pin the tensor gives izz = 0.0165 + 1.126 x 0.0655 m2 = 0.090
kg m2, as sim_changes says (old sim: 0.0188 + the crank 0.0206). The tensor is a
valid inertia matrix (principal moments 0.0127, 0.0214, 0.0338; the triangle
inequality holds by 0.6 %, so do not round it). The COM is on the pane bounds
the test uses (x offset 0.078, within 0.18 + 0.02). My point-mass estimate of the
COM x is -259 mm against -251.4: immaterial (7 mm) [E]. `crank_handle` 0.047 kg
with ixx 4.0e-5, iyy 4.5e-5, izz 7.3e-6 is valid (marginal triangle inequality).
Effects in the sim: the door is 2.5 x as heavy and 4.8 x as heavy in swing
inertia, the hinge friction 0.2 N m (0.43 N at the bar) stays far above the real
0.003..0.018 N m: harmless for a quasi-static swing.

## 4. The gripper (real fingers against the bar)

* Sim fingers (`finger_collision_boxes.json`, 19 boxes per finger, flat inner
  face at y = 0.1 mm over the whole length, tip chamfer on the outer side only):
  body half height 40.7 mm, finger half width 19.2 mm at the root, open gap
  100.2 mm. The head's z clearances: stage inner face 53.5 mm and arm inner face
  55.5 mm from the bar centre, so 12.8 / 14.8 mm to the body, and 34 mm to the
  fingers' z edge. The fingers open +-50 mm in the horizontal plane: in plan
  nothing of the head is within +-50 mm of the bar at z 127..165 (the head's
  material at the bar's height is the spine at x -333..-325, 121 mm inboard):
  **the finger boxes do not touch the head**. What limits is the gripper's rear
  body corner (+-92 mm wide, behind the fingers) against the spine/arms: 7.0
  mm in the box model, 8.6 on the CAD.
* **Finger travel**: bar 16 mm thin side: each finger goes from 50.1 mm to 8 mm
  (42 mm); the real usable gap is 91..95 mm [DS], so >= 75 mm of closing travel
  is spare. Any yaw of the free bar fits between open fingers (maximum width
  across the fingers is its 43 mm diagonal).
* **Pads at the bar** (`grip_depth_m` 0.015): the tool origin is the fingertip
  line, so the tip is 15 mm past the bar axis, the bar's far 5 mm sticks beyond
  the tips (that part has the 2.6 mm tip) and 31 mm of the 32 mm flat (R4
  corners take 4 mm each side of the 40 mm) is inside the fingers. The wedge
  width at d from the tip is 2.6 + 0.63 d: a contact patch of about 380 mm2
  per face nominal, about 230 mm2 after the real finger's T recess [E]. The sim's
  boxes make full flat contact, so **the sim cannot show the grip's real
  limit** (62 N hold per finger, mu 0.3..0.5 gives 37..62 N pull-out
  against the 30 N design load); the sim keeps `bar_c` mu 3.0.
  No change to `grip_depth_m`: moving the bar's centre by +-5 mm would trade
  patch area against the tip's 2.6 mm width, and nothing in D asks for it.
* The sim bar rests at the radial yaw (63.2 deg) because the SDF starts it
  there; the real free bar rests at any yaw, so the real first closing turns
  it: not testable in the sim.

## 5. Findings that sim_changes marked unverified

* **The door/right-wall overlap.** An offline 2-D box sweep of the SDF's
  `door_link` boxes against `base_link` (door angle 0..180 in 0.25 deg steps;
  oriented rectangles with z-intervals; the old SDF reproduces the repo's
  number: first overlap with `col_right_wall` at 136.5 deg, the repo says 136.3
  at 0.01 deg steps) gives, with the axis at the real pin and the patch's
  boxes, **first overlap with `col_right_wall` at 171.5 deg** (the STEP's first
  contact is 174.9 deg). The other overlaps (pane vs front-right bezel and top
  header at every angle) are the old ones; the new bend box only touches the
  left bezel and header at 0 deg. [RUN, box model only, not Gazebo.] So the
  "door past 136.3 deg" note in the SDF, `door.py`, `models/README.md` and
  `src/core/README.md` can be rewritten (the patch does) and HANDOFF 5f.10's
  first open item is resolved in the boxes, pending a simulator check.
* The planner: is a 1.0 mm closed-door overlap between the pane box and the
  bezel box (was 0.5) tolerated? The pane/header overlaps already exist at every
  angle and the demo works, so probably, but this was not run.

## 6. Minimal changes, in order, with what to run

Every step is one commit-sized unit; stop at the first step whose check fails.

1. **Hinge pin only** (`door.py` pin + `point_in_printer`, SDF joint pose +
   link pose + `door_hinge_axis` frame; tests per section 2). Check:
   `bazel test //tests/unit:test_door_model //tests/unit:test_arc_frames_math`
   (31 / 17 pass). Check the importer: `bazel run //tools/world:inspect_world`
   (or the deployed belief world) must show `door_hinge_axis` at (0.178446,
   0.208276, 0.279), and with the door closed `door_link` at (0.174, 0.205,
   0.279) (relative to the printer) and `crank_handle` unchanged; in Gazebo the
   door joint pose must be honoured (if Intrinsic's SDF import ignores `<joint>`
   `<pose>`, the door would swing about its origin: fallback is option A,
   door_link's origin moved to the pin, which changes every door-frame
   constant by (-4.446, -3.276) mm; I did not build it). Run the existing
   door demo at the old handle (`tools/printer/demo_open_door.sh`, simulator,
   not run here): expected belief door 135.0 deg and the bar tracking the
   arc: Gazebo's `crank_handle` pose vs `door.knob_in_printer(theta)` within
   1 mm at 45, 90 and 135 deg (if the SDF joint stayed at the origin while
   `door.py` rotated about the pin, the two would differ by up to 10.2 mm).
2. **Pane, flange, marker** (pane box, flange, bend, `OUTER_FACE_Y` 0.005,
   marker frame/tile, config y 0.210). Check: unit tests; in the simulator the
   marker is detected and the printer pose error stays < 2 mm (5f.5's 0.0016 /
   0.0010 m figures); the door still closes with the pane overlapping the left
   bezel by 1 mm (no planner collision at the closed-door look pose).
3. **Handle and head geometry** (bar to (-454, 28, 146), yaw, stages, arms,
   D1/D2/spine boxes, crank mass, door mass/COM/inertia, `KNOB_APPROACH_AZ_DEG`).
   Expected numbers (arc_math): radius 459.11 mm, azimuth -26.80 / 60.98 deg,
   max azimuth step 8.74 deg, grasp (0.5804, -0.2932, 0.425). Simulator: the
   pre-grasp moves (full collision checking) plan; the closed-door look pose
   and the approach clear the head (expected clearances in section 3: 7 mm
   at the grasp).
4. **Swing target.** Leave `target_deg` 135 for the first run: the tree plans
   each swing and falls back to 114, so the executed angle tells you what the
   boxes allow (2 mm at 135 predicts it may fail or touch in Gazebo, since the
   true grasp is off by up to 2 mm). Then, to plan 130 explicitly with no new
   tests, add 130 to `fallback_deg` (it snaps to waypoint 43 = 129 deg); or
   set `target_deg: 130`, `num_waypoints: 26` (5 deg steps: 115, 90, 60 stay
   exact). Either changes the expected tuples in `test_open_door_behavior`
   (the `(45, 135.0), (38, 114.0), ...`, "135 deg" step names and
   `total_angle_deg == -135.0` assertions, about 13 places) and the config
   test; not in the patch because I cannot run that test here.
5. Docs: HANDOFF 5f.8 / 5f.10 (bar height 0.175 "highest the top arm stays
   inside the door mesh"; "7.5 mm to the printer's left wall": now 12.7 mm
   in the boxes and the limiting item is the head at 7 mm; the 136.3 deg item),
   `tools/printer/README.md` lines 93 and 171 (the 7.5 mm side clearance and the
   2..6 mm budget now has 7 mm).

### Risks of these changes

* Joint `<pose>` handling by Intrinsic's world importer and by Gazebo is
  unverified (no joint pose exists elsewhere in the repo's SDFs). Highest risk:
  step 1.
* The door box is now 16 collision boxes heavier and the head reaches z 0.2665 and
  x -0.4805: more planner pairs (cheap boxes).
* The closed-door overlaps with the sim's bezel boxes (1.0 mm pane, touching
  bend): benign if the planner ignores the door/frame pair as it must today.
* 135 deg has 2 mm door clearance: a failure at the last waypoints is
  possible with a 2 mm grasp error.
* A heavier door (0.090 kg m2) changes the dynamics Gazebo sees after the
  release: the 0.2 N m friction keeps it where it is left (unverified).
* The arm's reach at the lower bar (z 0.425) and the nearer pass over the base
  axis (157 mm) is not computed.

### Not worth changing in the sim

The flexure travel (+-10.5 mm), the magnetic seat/breakaway (48 N pull),
`door_hinge` friction/damping, `crank_pivot` friction 0.002, `bar_c` mu 3.0
(lowering it to the real 0.4 tests a real grip the 1904 N sim gripper does
not have), `door.obj` visuals or D's STL, the 0.2 mm sticker thickness, the
fallback look poses (marker moves 2.5 mm), `grip_depth_m`, `approach_offset_m`,
the aim-4-mm-aside idea (it trades head clearance 11 mm for door clearance 1 mm
at 130 deg), `STRIP_EDGE_X` (added to `door.py` for the record only).

## 7. Unverified list

Everything on the Core One+ (Gen 2); the Intrinsic importer and Gazebo's
handling of the joint pose; the planner's treatment of door vs frame overlaps and
its collision margin; the arm's reach to the new grasp and swing end points; the
Bazel tests that import `intrinsic`/`cv2` (not run); the box model's equivalence
with the gripper mesh `gripper_end_collision.glb` (I used `check_D.py`'s body box
and finger boxes, which match the JSON); the mass/COM numbers (estimates).
Scratch scripts (not in the repo): `arc.py`, `chk.py`, `sweep.py`, `grip.py`,
`boxes.py` in the session scratch directory.
