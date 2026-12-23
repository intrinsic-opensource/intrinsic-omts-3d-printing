# Real arm with a camera: the RealSense D415 on the reBot's wrist

Plan for step 7 of `research/REAL_ARM_HANDOFF.md`: the real reBot finds the
40 mm cube with a wrist-mounted Intel RealSense D415 and the NVIDIA pose
estimator, instead of reading its pose from the belief world (`known_pose`,
step 6). Started 2026-12-16.

## Decisions (2026-12-16)

* **Camera:** a RealSense D415 on the wrist (mounted), device serial
  `002422064312`, the one PR #16 was developed with (`941323023034` is its USB
  descriptor's serial, not the device's), on gonzo-elitebook's USB 3
  (5 Gbit/s; not through the USB 2 extender, which failed to enumerate it).
* **Part:** the 40 mm cube, `ai.intrinsic.test_cuboid_40x40x40`, which PR #16
  validated with this estimator.
* **Code:** PR #16 (`origin/feat/realsense-adapter`, the reviewed form of the
  RealSense fork on legion) is merged into `feat/rebot-workstation` now, with
  `origin/main` (outfeed line, printer door), rather than waiting for it to
  land.
* **The real cycle stays pick at B, release at A**, no return and no press
  (step 6's decision).

## What PR #16 brings

* `services/realsense_driver/`: the driver as a cluster service
  (`ai.omts.realsense_driver`, privileged, host network, `/dev/bus/usb`).
  The bundle is a local podman build, about 3 GB, passed with
  `--repo_env=REALSENSE_DRIVER_BUNDLE=<absolute path>`.
* `models/realsense_d415/`: scene object, hardware device and config. The
  colour optical frame is the object's origin. Sensors: 1 colour, 2 depth
  aligned to colour (metres), 3 and 4 infrared.
* `//:perception_check_solution` with `--//:camera=realsense
  --//:realsense_driver`: the camera, the estimator and known parts, no arm.
  `rebot_solution` is Orbbec-only there.
* Tools: `capture_camera`, `calibrate_scene`, `calibration_to_scene`,
  `register_box`, `estimate_box` (`research/tools/README.md`).
* Measured (repeatability only, no ruler): the 40 mm cube at 0.58 m, centre
  spread 0.3 mm along the view, rotation 0.7 deg.

## Constraints that shape the plan

* **Depth range.** At 1280 x 720 the D415 measures nothing closer than
  0.39 m, and coverage is poor below 0.5 m (PR #16: on the cubes at 0.40 to
  0.44 m only 3 to 30% of pixels had depth and estimates drifted; at 0.58 m,
  97 to 100%). The sim cell's `view` puts its wrist camera 0.36 m from the
  bed. Two ways out, tried in this order:
  1. **A farther view pose,** with the camera 0.5 to 0.6 m from the cube, at
     the validated 1280 x 720. Needs a reachable pose (IK check first).
  2. **848 x 480 depth** (near limit about 0.26 to 0.31 m by calculation,
     unmeasured), if no far pose is reachable or the cube is too small in the
     image from there.
* **Where the driver runs.** Legion is tainted for GPU pods only, so the
  driver pod lands on gonzo-elitebook, where the camera is plugged in, and
  reaches the Zenoh router at `localhost:17447` (only exposed there). To be
  confirmed at the first deploy.
* **The bundle is built on legion** (podman; gonzo-elitebook has none) and
  copied to `~/.cache/omts/realsense_driver/` here. Legion's existing build
  (2026-12-10) has the old asset id and can't be reused.
* **The camera's pose comes from the wrist mount.** The camera object is
  attached to the flange, like the sim Orbbec
  (`configs/rebot/orbbec_gemini.updates.pbtxt`), at the measured offset. Any
  error there shows directly in the cube's estimated pose in `root`.
* **A deploy removes registered estimators;** the cell registers its own at the
  start of a run (`vision.registration`).

## Steps

Each step ends in a demo. Arm moves need someone at the E-stop.

### 7a. Merge (no hardware) — done 2026-12-16

Merge `origin/main`, then `origin/feat/realsense-adapter`, into
`feat/rebot-workstation`; resolve the conflicts (9 files at the first look:
`BUILD`, `src/main.py`, `src/behaviors/machine_tending_bt.py`,
`src/hardware/robot.py`, tests, and the handoff docs). Keep the real-arm work
(`--//:rebot_hardware=real`, `icon_jaws`, `known_pose`, `stop_after`).

*Demo:* `bazel test //tests/...`, `bazel build --nobuild //...`, the real
build, and the sim reBot build all pass.

*Done:* `eebb5de` (main) and `9c987c0` (PR #16). 57 tests, lint, analysis,
the real and sim reBot builds, and the analysis of `perception_check_solution`
with `--//:camera=realsense` pass. The RealSense section of `HANDOFF.md` is
5h, the real arm 5g. One change: `test_cube40_reach` asserts 0.15 rad at the
grasp instead of 0.3, because with the real arm's limits joint2 sits 2.78 of
2.97 rad there (0.19 rad). PR #16 also brought `configs/rebot/cube40.updates.pbtxt`
and `app_config_cube40.yaml`, a simulated layout of the cube where the
RealSense measured it from a fixed mount; 7c replaces the fixed camera with the
wrist one.

### 7b. The camera through the cluster, no arm

* Rebuild the bundle on legion from the merged branch
  (`services/realsense_driver/build_image.sh`, `build_bundle.sh`), copy it
  here.
* The device config gets this camera's serial.
* Deploy `perception_check_solution --//:camera=realsense
  --//:realsense_driver` (it replaces the reBot solution while up; arm off).

*Demo:* the driver pod runs on gonzo-elitebook; `capture_camera` gets the four
images; `register_box` and `estimate_box` give repeatable poses for the cube
held in front of the camera at 0.5 to 0.6 m (this also exercises the pose
estimator on legion).

### 7c. The D415 in the real reBot build, no arm motion — done 2026-12-16

* `rebot_solution` with `--//:rebot_hardware=real` carries the D415 (scene
  object, hardware device, driver service) instead of the Orbbec; sim keeps
  the Orbbec.
* `configs/rebot/real_arm/realsense_mount.updates.pbtxt` attaches the camera
  to the flange at the measured offset.
* The estimator's sensor ids follow the camera; the 40 mm cube's scene object
  and estimator are in the real build.

*Demo:* with the arm at home, a capture from the deployed cell; the cube on a
known spot, its estimated pose in `root` against a tape measure.

*Built (2026-12-16):* `--//:rebot_hardware=real --//:camera=realsense
--//:realsense_driver` swaps the Orbbec (device, driver, mount, estimator
config) for the D415 as `realsense_camera`; other uses of the camera flags in
`rebot_solution` fail analysis. The cube's scene object comes from
`--//:test_parts`. Deploy command: `research/REBOT_OMTS_APP.md`, "Deploy for
the real arm". `app_config_real.yaml`'s vision section still names the Orbbec;
it is unused with `known_pose` and changes in 7f.

*Done (2026-12-16):* deployed (`ef5e6d2`); with the arm at home, a white 40 mm
cube on the table estimated five times within 0.8 mm, at 637 mm forward, 3 mm
right, its centre 12 mm above the base's zero (the table is about 8 mm below
it, so 20 mm above the table, as a 40 mm cube's centre is); the tape confirmed
the position. A black cube estimated as well (573 mm forward, 3 mm left, 12 mm
up). With the measured mount, no hand-eye calibration so far. `estimate_box`
needed a fix for a camera off root (`815a74d`): the estimator returns the
pose in the camera's frame, and the skill writes it as if in root.

### 7d. A view pose

* Find a pose that puts the camera 0.5 to 0.6 m from the cube at B, looking at
  it, and that the arm reaches (IK scan as in step 6's height check), clear of
  the support. Store it as the real build's `view`.
* If none: 848 x 480 depth through the driver config, and a closer view.

*Demo:* the arm moves to `view`; a capture shows the whole cube with full
depth coverage; the estimated pose in `root` against a tape measure, within
a few mm.

*Done in part (2026-12-16):* `research/tools/view_scan` finds view poses
offline (IK with joint margins; `--straight` keeps joints 1, 5 and 6 at 0).
`configs/rebot/real_arm/view.updates.pbtxt` is the straight view, 0.5 m, 40
deg down. The arm reached both views. A black 40 mm cube on the table (not at
B) estimated within 1.5 mm across 3 runs, 633 mm forward, 61 mm right; the
tape says 628 and 65. The height is off: from the first view (base turned
0.41 rad, joint5 turned back) 18 mm too high, from the straight view 10 mm;
at home it was right. So the camera's pose in root depends on the arm's
posture by about 10 mm here, beyond the mount. Suspects: compliance or play
the joint sensors do not see (the arm flexes a few degrees when pushed; if
the sensed angles follow, the world sees it and it is not the cause), or
small zero offsets in the pitch joints. 7e's hand-eye calibration over
several postures, or a check of the pushed joints' sensed angles, tells them
apart.

### 7e. The estimate against the arm

Move the tool to just above the *estimated* grasp, then to a few mm over it
(arm moves only, no grasp), and measure the miss with a ruler. If it's beyond
a few mm, a hand-eye calibration (Core's `calibrate_camera_to_robot`, with a
calibration pattern on the table) replaces the measured mount.

*Demo:* the miss is within the jaws' margin (15 mm a side open on a 40 mm
cube; aim for 5 mm or less).

*First run (2026-12-16), a miss:* `research/tools/grasp_hover` plans the
grasp for the estimated cube with the cell's real-cube settings (75 deg tilt,
90 deg yaw symmetry, 60 mm pre-grasp; `ai.omts.plan_cuboid_grasp` with `root`
as its camera), writes `hover_pregrasp`, `hover_grasp` and `grasp_hover` (the
grasp 30 mm back along the approach) and checks each against IK; nothing
moves. Cube estimated from home at (0.638, -0.034, 0.012) m in root. The arm
went home -> `hover_pregrasp` -> `grasp_hover` (linear), its sensed joints
within 3 mrad of the plan. A photo from above: the cube's centre about 21 mm
to the robot's right of the jaws' centre line, the tips about 14 mm before its
near face (10 planned), the height about right. A 21 mm side miss is beyond
the jaws' 15 mm margin.

Holding `grasp_hover` (stretched out, joint2 at 2.44 rad) for several minutes,
about 19 minutes after enable, joint2 left its run mode with RobStride fault
0x10 (likely the stall/overload protection; 0x4 would be over-temperature).
Do not park stretched poses: measure and back off. The arm's
`motor_temps.py` (strang) shows temperatures, with `candump` (can-utils,
not installed here).

### Joint zeros (2026-12-16)

* **The mount, from its STL** (`D415_B601_Wrist_Mount.stl`): its clamp
  (20.4 mm opening) sits over the gripper body's top boss (20.1 mm, x -103.2
  to -83.1 mm from the tips, top at z +34 mm in `gripper_end`). The camera's
  front-face centre is 148.8 mm from the tips at 39.7 deg above and behind
  (measured: 150 mm at 39 deg); centred, no yaw, no roll; the optical axis
  30.0 deg below the approach. In the flange frame the lens is at (95.1, -34,
  51.7) mm. `realsense_mount.updates.pbtxt` has (88.5, -34, 45.1) mm and 27.1
  deg: it was measured from the table at home, where the model puts the tool
  2.9 deg below level (joint2 0.05). Nothing in the mount explains a side miss.
* **Rest is the model's zero:** with the arm folded at rest, a level read 0
  on the upper arm, the forearm and the gripper (relative to the table), and
  joint1 was squared with the base by hand. That pose is every joint at 0 in
  the model, and it is how Seeed zeroes the arm (LeRobot's `lerobot-calibrate`,
  MotorBridge Studio's zero: the pose held becomes zero; the docs give no
  alignment method). The joints read there, with the old offsets: joint1
  +0.0420, joint2 +0.0298, joint3 -0.0002, joint4 -0.0002, joint5 +0.0228,
  joint6 -0.0232 rad. joint1's 2.4 deg is the "not square at home" seen
  before; joint5's 1.3 deg turns the gripper sideways, toward the side miss.
* **The new offsets** (`configs/rebot/real_arm/b601_rs.local.cfg`, set in
  software, nothing written to the motors): joint1 0.0420, joint2 -0.0052
  (was -0.035), joint5 0.0228, joint6 -0.0232 (then -0.0447, below); the
  module config regenerated.
  Step 6c's joint2 offset came from the jaws sitting 15.5 / 16.2 mm low 0.47 m
  out at two heights, read as a zero offset because the drop was the same at
  both; but the reach, and so the gravity moment, was the same too, so
  gearbox or link compliance (before the motor encoders' view) fits as well.
  The level says the zero was not it; expect the jaws to droop under load at
  full reach again.
* **Deployed, with the mount from the STL** (`realsense_mount.updates.pbtxt`:
  lens (95.1, -34, 51.7) mm on the flange, 30 deg below the tool axis). At
  rest the joints read within 0.002 rad of 0.
* **joint6 corrected again:** at home the D415's image showed the far edge of
  the cutting mat (squared with the base) 1.56 deg low on the right. Rolling
  joint6 to -0.0215 rad (sensed; -0.0175 commanded, the rest is the wrist
  giving under the gripper's weight) brought it to 0.37 deg, and that pose
  became the zero: offset -0.0232 - 0.0215 = -0.0447, deployed. At home the
  edge now fits 0.30 deg (about 0.0055 rad more would level it, about 1 mm at
  the cube), and a level across the gripper reads 0 there. So the level at
  rest missed about 1.2 deg of roll; joint6's zero was off, not the camera in
  its cradle. The fix moved the estimate 3.9 mm sideways, as a 1.2 deg roll
  about the tool axis should at home.
* **Still to redo:** `view`, `home` / `park_left` (joint2 0.05 now sits 2.9
  deg above the stop, which reads about 0), the A frames.

*Second run (2026-12-16, new zeros and mount):* the 40 mm cube on an A3
cutting mat squared with the base, estimated once from home at (0.607,
-0.030, 0.020) m in root. Tape: 615 mm forward, 28 mm right. `grasp_hover`
reached its plan within 3 mrad (jaws closed: the claw came back closed after
the power cycle). Photo from above: the tips about 17-18 mm before the
cube's near face (10 planned), the cube's centre about 7-8 mm to the robot's
right of the jaws' centre line.

* **Forward and height, the camera:** the estimate is 8 mm short (607 vs 615)
  and about 5 mm high (19.8 mm against about 14-15: table about 8 mm below the
  base's zero, the mat 2-3 mm, half the cube). The line of sight runs about
  35 deg down, so a point placed 10 mm too near along it lands 8.2 mm short
  and 5.7 mm high: both errors at once, which a pitch error cannot give.
  Suspects: the mount's origin at the housing's front face while the colour
  lens's optical centre sits behind the glass (move the origin about 10 mm
  back along the optical axis), or a depth bias at 0.5 m. The depth image
  agrees with the estimate (the cube's top 40 mm above the mat), so it is not
  the estimator's fit.
* **Sideways, the arm:** the estimate is 2 mm off (30 vs 28 mm right), but the
  jaws stopped about 21 mm right, about 9 mm left of where they were sent:
  about 0.8-1 deg at 0.6 m, so joint1 or joint5's zero (both squared by eye)
  is still off.
* **Next:** square joint1 and joint5 more precisely (the gripper against the
  mat's grid), move the mount's origin back about 10 mm (or a hand-eye
  calibration over several poses, which separates mount from joints), then
  the hover again. The real printer stands about 0.8 m in front of the arm
  (depth: its front 0.79-0.83 m out, 0.16 m right to 0.18 m left) but the
  cell still has it moved away (`printer_away`): the planner does not see it.

*Third run (2026-12-17): the camera and the tool frame check out, the
shoulder sags.* Measured with a tape, the arm at rest (all joints within 0.02
rad of 0) unless noted. In the model the table is the base's bottom face
(z 0; `rebot_ground`'s top), not 8 mm below it as the second run assumed: that
assumption, not the camera, made the "5 mm high, 10 mm too near" reading
above.

* **The mount, with the D400 datasheet** (337029-017): the depth origin is the
  left imager, 1.1 mm behind the front glass, 35.2 mm to the robot's left of
  the 1/4-20 centreline; the D415 is 99 x 23 x 20 mm. The mount moved to
  (95.7, -35.2, 50.8) mm on the flange, and `models/realsense_d415` got the
  datasheet box.
* **Depth:** a wall 70 cm from the glass (tape) fits 698.6-700.3 mm
  perpendicular, so depth is right to 1-3 mm.
* **The camera's height at rest:** the shoulder axis 144 mm above the table
  (model 145); the glass centre 310 mm (model 312.5); the depth's table plane
  309.2 mm from the depth origin, its tilt within 0.2 deg (pitch) and 0.4 deg
  (roll) of the model. joint6 reads +0.036 rad when the arm goes limp at rest,
  and the image's roll agrees with that reading, so read the encoders, not
  "rest = 0", whenever the camera's pose at rest matters.
* **The estimator is about 7 mm short:** the cube at a taped 590 mm forward,
  centred, estimated once from rest at (583.4, +1.7, 23.1) mm in root and once
  from home at (582.5, +1.0, 21.2) mm (height right: 22.5 on the 2.5 mm mat).
  Rest and home agree, so home's pose adds nothing; the forward error is the
  estimate's (the second run's 8 mm too).
* **The tool frame is right:** at home the fingertip is 204 mm above the
  table, the model's tool frame 205.3.
* **The hover, and the sag:** `grasp_hover` from the home estimate; the sensed
  joints matched the plan within 0.4 mrad, read twice while holding. The model
  puts the tip midpoint at (554.3, 29.5) mm; side photos (the cube's 40 mm for
  scale) show it about 12 mm above the table and 19.5 mm before the cube's
  face (taped face at 570, so about 550.5 forward): 17.5 mm low and 4 mm
  short. A 1.9 deg (33 mrad) droop about the shoulder gives both (the tip is
  534 mm forward of and 115 mm below the shoulder axis: 17.6 down, 3.8 back);
  one about the elbow would pull the tip back about 13 mm. The encoders read
  the commanded angle, so the droop is beyond them (gearbox compliance or
  backlash, or the links), and no zero fixes it. It matches 6c's 15.5-16.2 mm
  low at 0.47 m. Sideways the jaws were about 4 mm to the robot's left of the
  cube's centre (top photo, rough).
* **joint2 faulted again** holding the hover (joint2 2.29 rad), this time 0x14000;
  the arm dropped to rest. Recovery: `inctl icon clear-faults` twice, `enable`,
  `sync_joints_from_icon --write`. Take the photos and go home; do not hold.
* **The pose estimator hung** once after a restart of the solution: the request
  stopped after "Extracted depth map", GPU idle. Deleting its pod fixed it; it
  finished the queued request, kept the registration and answered the next.
* **Next:** measure the sag against the load (tip height against the model at
  a few reaches, home between each), to correct planned grasps or keep them
  close; then the estimator's 7 mm.

*Sag series and the fix (2026-12-17): the shoulder and elbow flex beyond their
encoders; the chain now reports the real angle.*

* **The flex is real and the encoders cannot see it.** A hand push at S400
  (0 1.217 0.140 1.078 0 0) moved the tip ~4 cm and the encoders followed it,
  springing back within 1 mrad: the visible stiffness is kp (200 at joints
  2-3, 50 at joint4). The loaded sag is not that: at every loaded pose the
  encoders read the command within ~1 mrad while the fingertip sat 9-12 mm
  below the model (RobStride encoders are before the gearbox). A dial check
  parallel to the shoulder axis moved ~1 mm with the load: some baseplate or
  housing flex too.
* **Sag series** (caliper, fingertip to the table; arm home between poses;
  `~/omts-tools/captures/sag_series.jsonl`, poses and torques logged with
  `~/omts-tools/sag_pose.sh`): 12 poses, 2 jaw tilts, model always high by
  7.5-12.7 mm except at home (205.3 model, 204 measured). A first reading of
  45 mm at FD15 was a misread (58.7 on a repeat at the same command).
* **The tool length is right:** flange (back of the flange plate, where it
  meets the joint6 motor) to fingertips 166 mm against the model's 166.2
  (`~/omts-tools/figures/tool_length.png`). Fixed joint offsets do not explain
  the series either (and the levels read 0 at rest).
* **Fit:** real angle = encoder - c x holding torque, with the gravity model's
  torque (the camera added, faded at rest as the loop does): c2 3.3, c3 2.1
  mrad/N·m, rms 1.6 mm over the series. Predicted before measuring: P6 0.8,
  P7 -1.5, P10 0.7, P9 -2.9, FD15b 0.3 mm off. A constant 1.4 mm offset
  remains in the fit (all heights from the table); unexplained, small.
* **The fix is in the chain** (actuator_chain `31158ed` on `feat/rebot`):
  `joint.N.compliance_rad_per_nm` reports encoder - c x the model torque and
  sends setpoint + c x it, so ICON's FK, the planner and the belief world all
  see the real angle. In `b601_rs.local.cfg`: joint.1 0.0033, joint.2 0.0021,
  and the D415 on the last link (`joint.5.mass` 1.00, `com` 0.010 0 0.0585),
  which brings the model within ~0.2 N·m of the measured torques at FD15b.
  Checked after the redeploy, model from ICON's joints against the caliper:
  FD15b 67.1 / 66.6 (was 67.8 / 58.7), P6 39.5 / 38.2 (was 39.8 / 29.5).
* **The cube's spot at 582 mm is out of reach for a hold:** any tip pose
  over it needs about -11 N·m at the shoulder, and jaws straight down are not
  reachable there at all. Straight down stays under ~8 N·m only to ~330 mm
  forward (-7.2 at 300). The limit is the RS06 firmware's stall protection,
  not a config (actuator_chain `docs/reference/robstride_overload_ratings.md`,
  from RobStride's manual): a held joint keeps 8 N·m indefinitely, 11 N·m
  about 200 s cold, 17 N·m 15 s, 20 N·m 11 s. The two 0x14000 trips were
  minutes-long holds while measuring; a grasp passing through 11 N·m in
  seconds is inside it. Seeed rates the B601-RS for 2.5 kg, with 5 kg in
  "short-duration tests" (product page; no reach or pose given): at reach that
  is far past 8 N·m on the shoulder, so it cannot be a hold.
* **Self-collision the planner allowed:** P1 (link5 4.9 mm from link2 in the
  model) touched the joint2 housing. The collision geometry needs padding;
  meanwhile test poses keep >= 50 mm model clearance.

*First real grasp (2026-12-17): estimated, picked, lifted and set back.*

* **The cube** stood about 450 mm forward on the mat, centred (placed by eye
  at "430").
* **From home the estimator chose the wrong object:** 813 mm out and tilted,
  a dark cube-like print inside the printer at the back of the image; the real
  cube sat at the image's bottom edge beside the finger
  (`~/omts-tools/captures/cube_430`). A view pose looking down at the cube
  fixes both: `view_scan --target 0.43,0,0.0225 --straight --distance 0.40
  --elevation 60` gives 0 0.538 0.694 -0.680 0 0 (elbow ~7 N·m, 116 mm
  self-clearance); the printer is out of frame (`cube_430_view`). One estimate
  there: (454.4, +4.4, 24.4) mm in root, upright, faces square within 1-2 deg;
  the height is right (22.5 expected on the 2.5 mm mat). The registration is
  lost on a redeploy: run `register_box` first.
* **The grasp:** `grasp_hover --tilt 60 --approach_offset 0.06 --hover_offset
  0` (jaws 30 deg below level): pre-grasp (402.5, 3.5, 54.4) mm, joints
  -0.003 1.461 0.299 0.638 0.012 0.007 (shoulder -5.3 N·m); grasp at the
  cube's centre, -0.005 1.823 0.491 0.808 0.009 0.005 (shoulder -7.7). The
  cube's belief object was parked under the table (the planner refuses the
  approach into it and `move_to_frame` has no collision exclusion; the app's
  pick adds a gripper-part rule instead). Sequence: open to 70 mm, planned
  move to the pre-grasp, LINEAR in, close (to 36 mm, grip 0.45 N·m), LINEAR
  back to the pre-grasp as the lift (30 mm up, 52 back), 3 s, LINEAR in, open,
  out, home. The jaws stopped on the cube at 38.8 mm and held it through the
  lift and the pause.
* **The jaw skills report done before the jaws arrive:** the open "failed" at
  40.7 mm and the jaws reached 70.2 mm a moment later (the claw takes ~4 s at
  1 rad/s; the skill checks after a fixed settle). Worked around with a 5 s
  wait and a read of the fingers (`sync_joints_from_icon` without `--write`
  prints them); not fixed.
* **The code-execution pod restarted** during the sequence (twice so far this
  deploy): the move home failed with "Solution not ready" and went through
  a few seconds later, the arm waiting at the pre-grasp.
* **Next:** the printer back in the real cell (2026-12-17: `printer_away`
  removed; the default layout puts its origin at root (0.5895, -0.0064, 0),
  the enclosure's front edge at x 0.383 m, the closed door's glass at 0.361,
  the display and dial unit at the bottom at 0.326, 415 mm wide), then 7f.

*Into the printer mockup (2026-12-17, afternoon): grasped on a box, refused
on the bed.*

* **On a box in front of the printer:** the cube on the Prusament box,
  estimated at (508.9, 1.5, 200.4) mm, grasped at tilt 75 (pre-grasp shoulder
  -5.2 N·m, grasp -7.6), closed at 40.2 mm, held, set back, home.
* **A view further back:** `view` is now `view_scan --distance 0.6 --elevation
  40` (joints 0 0.515 1.357 -1.017, elbow ~4.3 N·m), 78 mm further back and
  63 mm higher, so the bed is not too close for the D415's depth.
* **The SAM 3 prompt:** "object on a table" found nothing on the bed (best
  score 0.12 < 0.25); "black cube" found it at 0.98, as its own estimator
  (`register_box --pose_estimator ai.omts.test_cuboid_40x40x40_cube_estimator
  --text_prompt "black cube"`). 7f's `vision.registration` prompt needs the
  same change.
* **The mockup's bed is not the Core One's:** first ~64 mm above the model's
  bed (top at 143 mm, already the Core One's lowest), then, lowered, 43 mm
  below it (cube centre estimated at 119.6 mm). `--//models/printer:bed=mockup`
  builds the printer with its bed 43.4 mm down and the base's collision box cut
  by as much (`models/printer/BUILD`). The visual frame (`frame.obj`, one
  object) keeps the old bed platform at z 118-146 mm: drawing only, no
  collision.
* **Planner refusals:** with the printer back, every grasp went through the
  printer model. On the 64 mm-higher bed, tilt 75 put link4 4 mm into
  `col_front_mid_rail`; on the lowered bed (mockup model), the pre-grasp
  planned and the LINEAR move in was refused. The blocker left is the
  gripper's collision mesh (`gripper_end_collision.glb`, 184 mm across the
  jaws) against `col_internal_left_tower` (face at y +121 mm) with the cube
  estimated at y +27: -1 mm, 58 % of the way in. The cube was estimated at
  y +27 twice, before and after it was centred by hand; the sideways bias is
  unmeasured.
* **The grasp pose sits above the 8 N·m stall rating:** shoulder about -10 N·m
  at the grasp on the low bed (-9 on the high one), inside the RS06's
  11 N·m / 200 s band. Don't linger there.
* **The printer's collision boxes against its visual mesh (2026-12-18).**
  `frame.obj` has long triangles (26,072 over 20 mm, up to 496 mm), so it must
  be sampled densely (at most 4 mm apart) before any fit; sampling each
  triangle on a fixed grid called the towers "4 % full" (the note before this
  one said so, wrongly) and a refit from it dropped 61 % of the front mid
  rail. Densely sampled, the left tower's mesh fills its box at 1 cm, so the
  planner's refusal at y +121 is backed by the mesh. Refits of the boxes to
  the mesh (split boxes, the side walls as a panel plus frame strips, boxes
  for the Z shafts and corner posts) were tried and reverted; the detailed
  model keeps its 13 boxes.
* **The safe box instead:** `--//models/printer:collision=safe_box` replaces
  the base link's boxes (all but the front dial's) with the enclosure around
  a box drawn in RViz: below, above, the two sides and behind, front open.
  The box (root, mm): x 383..717, y -130..+131, z 100..381
  (`models/printer/safe_box.json`; `~/omts-tools/rviz_ghost/run_safe_box.sh`
  edits it, `bazel run //research/tools:safe_box_collision` writes
  `safe_box_collision.xml` from it). It combines with `bed=mockup`.
  * Next: measure the real gripper's width across the jaws against its
    184 mm collision mesh.
* **After a redeploy:** the ICON pod may stay on the old arm module (sync fails
  with `BeginCycle: rebot: Timeout after 500 ms`, the module log says
  "waiting for ICON"): delete `rs-icon-0`. Restart `rs-flowstate-ros-bridge-0`
  for RViz to show the new model. RViz draws these Z-up `.glb` meshes turned
  90 deg when published as mesh markers; `~/omts-tools/rviz_ghost/` converts
  them to STL for ghost poses.

*The printer where it stands, an overload trip, and a full cycle on the bed
(2026-12-18).* The real build's printer pose is now its own
(`configs/rebot/real_arm/printer.updates.pbtxt`, over the shared layout the
sim cell keeps).

* **Finding the printer with the camera:** a D415 capture with the encoders
  synced, deprojected into root. The table comes out at z 0, level within
  0.5 deg, which checks the camera's pose. The printer stood 105 mm further
  than the model: the bed's front edge, the front panel and the table's edge
  all agreed, and so did a tape (front face 490 mm from the base centre). From
  the rest pose, a printer this close puts the front of the bed under the
  D415's minimum range; capture from `view`.
* **A grasp near the bed's centre trips the shoulder:** the cube at 674 mm,
  tilt 55, planned with 1.9 cm clearance. The shoulder held about -12.5 N·m at
  the pre-grasp and -14.5 at the grasp; the jaws closed on the cube (40.0 mm).
  After about 40 s above 11 N·m, 27 s of it at -14.5, joint2 faulted (0x12,
  its overload protection) and ICON disabled motion. The lift's "planning
  failed" came 0.7 s after the trip, so it was not a collision. Figure:
  `~/omts-tools/figures/grasp_fail_1218.png`.
* **Shoulder load against reach** (model, best tilt, cube 40 mm on the bed):
  about 0.33 N·m more per cm, 8 N·m at 500 mm, 10 at 555, 14 at 680. Keep
  grasps within about 500 mm of the base. The back half of the bed is out of
  reach for a hold, whatever the printer's distance.
* **Recovery:** the arm had been powered down and put home by hand, so the
  motors did not answer on the bus (clear-faults: "no reply ... send failed")
  until it was powered again. Then `inctl icon clear-faults` twice and
  `inctl icon enable`.
* **The printer moved closer:** front face 385 mm by tape; the D415 from
  `view`, its points aligned to the first placement's capture (median 2.9 mm),
  says 378 mm, 0.4 mm sideways, no yaw. The camera's numbers are used (origin
  0.5843, -0.0013), as the grasp is aimed with the same camera from the same
  pose; the two captures' tables differ by 4.8 mm in height, a measure of the
  camera's pose error between rest and view.
* **Bed height:** from `view` the bed is at 98.6 mm and the cube's bottom at
  98.4, matching the mockup model's 99.6. From rest, at the first placement,
  the bed read 92 mm: the same few-mm pose error, not the bed.
* **The full cycle, done:** the cube 67 mm behind the bed's front edge,
  estimated at (501, 6, 118) mm; tilt 55 (offline: at least 2.7 cm clearance,
  shoulder -6.4 N·m at the pre-grasp, -8.4 at the grasp). Open, pre-grasp, in,
  close, lift (holding, 39.4 mm), set down, open, out, home: about 2 min, no
  faults, about 21 s at the grasp (the close command alone takes about 10 s).
  The script lifts straight after the close and reads the width once lifted.
  `move_to_frame` exits 0 when a move fails: check its output for "[✓]",
  for the move home too.

*The printer to the left, and a view square to it (2026-12-18, later).*

* **The printer moved 21 cm to the robot's left** (front face 390 mm, by
  tape). The D415 from the new view, its points aligned to the first
  placement's capture (median 2.0 mm, 78 % within 5 mm), puts it at origin
  (0.5917, 0.2113), yaw 91.0 deg, front face 385 mm
  (`configs/rebot/real_arm/printer.updates.pbtxt`).
* **A view posed by hand:** with the solution stopped, the arm was posed
  with the motors off while `~/omts-tools/rviz_ghost/live_view.py` read the
  encoders (`chain_cli probe`, about 0.4 s a read, torque off) twice a second
  and drew the arm and the camera's view in RViz. The held pose (yaw +4.5 deg
  off square, roll -2.1) was solved with `kin.py` to the nearest exactly
  square one: the optical axis along +x, 42.5 deg down, the lens on the
  printer's centreline, the bed's centre 0.51 m away at the image's centre,
  all four corners in view, 0.49 rad from the limits, the shoulder holding
  about -1.9 N·m (`configs/rebot/real_arm/view.updates.pbtxt`). The arm
  reaches it within 0.0014 rad. Joint1 alone (the base turned 20 deg) gave a
  view of the bed at an angle; joint5 turns the camera back square.
* **The sideways move costs reach:** the bed's centre is now 0.61 m from the
  base's axis (shoulder about 12.7 N·m at a grasp). The gripper (184 mm
  across the jaws) must stay within about 2 to 4 cm of the printer's
  centreline to clear its sides, so the grasp spot is the bed's front edge on
  the centreline: about 0.50 m out, shoulder 9.2 to 9.6 N·m at the grasp,
  7.5 to 7.9 at the pre-grasp (tilt 55, 1.8 cm clearance; offline).
* **Bed height from this view:** the depth puts the bed at 90.5 mm and the
  cube's bottom at 90.1, 9 mm under the mockup model; the earlier, straight
  view read 98.4 on the same bed. The camera's pose error differs between
  views by about that much.
* **Motor temperatures:** the 0x12 trip is the firmware's winding-temperature
  model (stall overload, 145 °C winding limit) with over-current, not the
  thermistor's over-temperature bit. The arm module does not report the
  motors' temperatures; with the solution stopped, `chain_cli monitor` shows
  them. RS06 stall times: 8 N·m indefinitely, 11 N·m 200 s, 17 N·m 15 s
  (actuator_chain `docs/reference/robstride_overload_ratings.md`).

*A full cycle from the square view (2026-12-18, later).*

* **Estimate:** the cube near the bed's front edge, at (486.8, 222.0, 110.0)
  mm in root, 535 mm from the base's axis. Offline, tilt 55: 1.8 cm
  clearance, shoulder 10.4 N·m at the grasp and 8.8 at the pre-grasp.
* **The cycle** (`grasp_hover --tilt 55 --approach_offset 0.06`, the tools'
  steps as before): open, pre-grasp, down to the grasp (LINEAR), close, lift
  to the pre-grasp (the jaws held at 39.6 mm: the cube was in them), set it
  down, open, retract. All ran with no fault; the arm held the grasp pose
  for about 17 s and the set-down for about 10 s
  (`~/omts-tools/captures/estimate_square_edge/`).
* **Home from the pre-grasp failed to plan:** `move_to_joint home` failed in
  4 ms of planning (the planner logs no reason), while `move_to_frame view`
  from the same pose seconds later planned and ran, and home from `view`
  then ran too. A failure that fast points to a collision check on the
  request rather than a search that ran out; the likely cause is the first
  stretch of a joint-space path to home against the enclosure walls around
  the safe box (the collision boxes the safe_box flag builds; the safe box
  itself is not in the model), with the gripper 1.8 cm from them. Not
  confirmed. Until it is, leave the printer
  through `view` before going home.

*The estimate's 5 to 9 mm error, traced to the camera's pose in root
(2026-12-22 to 23).* The grasp of the estimated cube left 23.2 mm between
one jaw and the cube and 5.3 on the other: about 9 mm off centre. No
compensation: the cause was looked for instead. Nothing in the configs has
changed yet.

* **Ruled out:**
  * Colour against depth: with the driver's TF bridged into RViz
    (`realsense_camera/body` is the colour optical frame; the driver's
    factory extrinsics put the depth frame, the left IR camera, 15.2 mm along
    the image's x), the depth cloud and the colour image line up on the
    cube.
  * The estimator: its cube sits on the depth cloud.
  * The mount's place: at the calibration view, the D415's front-bottom
    corners (399.2 / 398.6 mm) and the fingertips (269.4 / 269.1) measured
    from the table match the model.
  * The depth's scale: a printed checkerboard (9 x 6 inner corners, 25 mm
    squares, checked with a caliper) measures 24.97 mm through the depth.
    The colour corners alone (PnP with the driver's intrinsics, no depth)
    and the depth agree on where the board is to about 3 mm.
  * The colour intrinsics: a free focal length in the fit below moves by
    -0.5 +- 0.4 %.
* **The symptom:** the depth falls short of the model's table by 5.7 mm at
  0.49 m and 8.1 mm at 0.61 m (1.2 to 1.3 % of the range), and at the
  calibration view the cube is estimated 6 mm high (29.0 mm against 23). From
  that view, the colour corners alone put the board, flat on the mat, 8 mm
  high and tilted 1.4 deg. An error that grows with range while the depth's
  scale is right is an angle: about 1 to 2 deg in the camera's pose in root.
* **The calibration** (`~/omts-tools/captures/grid_calib/`, `RESULTS.md`
  there): the board flat on the table (z 0.1 mm); 9 views (the calibration
  view plus 8 at 0.39 to 0.51 m, 16 to 45 deg off vertical, joints 4 to 6
  varied, at least 10.9 cm from the printer). The fit uses only the colour
  corners: pixel = K inv(FK(q + dq) tool_t_camera mount) board.

  | Model | RMS | Result |
  |---|---|---|
  | As built | 8.33 px | |
  | Mount + board | 2.83 px | mount turned (-1.29, 0.68, 0.27) deg, moved (-1.9, -13.6, 3.3) mm (camera axes) |
  | Mount + board + zero offsets of joints 2 to 5 | 2.03 px | j2..j5 (-0.77, -0.94, -0.40, -0.66) deg; mount (-0.55, 0.73, 0.29) deg, (-2.8, -7.8, 0.0) mm |
  | Mount + board + focal length | 2.83 px | focal -0.5 % +- 0.4 % |
  | Joints + board tilt and height free | 1.51 px | the board 17.5 mm above the table: not physical |

* **The depth, not used in the fit, agrees with the joint model:** the
  board's height from depth goes from +1.7..+8.1 mm (as built) to
  -3.6..+0.5 mm across the views. At the calibration view the model turns
  the camera 1.8 deg and moves the lens about 7 mm. The old estimate there
  moves from (-6.3, 395.7, 28.4) to (2.7, 394.4, 22.2) mm: the height within
  1 mm of 23, and a 9 mm sideways shift, the size of the grasp's offset.
* **Not pinned yet:**
  * Joints 2 and 3 trade against each other (correlation 0.95; leaving one
    view out moves joint2's zero between +0.1 and -1.9 deg).
  * The mount's -7.8 mm shift trades against its rotation (0.95), and the
    corner measurements do not support it.
  * Joints 1 and 6 cannot be seen with one board on the table: joint1 turns
    like the board's yaw, joint6 like the mount about the flange's axis.
  * The nine views held about the same shoulder and elbow loads (1.5 to 4
    and 3.8 to 6.2 N·m), so a zero offset and the gearbox giving under
    gravity (6c's question) look the same here.
  * Three views (v1, v3, v6) had 40 to 50 % valid depth on the black ink at
    a steep angle. That does not affect the colour fit.
* **Next:** a second series with a wider reach, height and load, to separate
  joint2 from joint3, and a zero from compliance. Then apply the result (the
  offsets in `b601_rs.local.cfg`, the mount in `realsense_mount.updates.pbtxt`)
  and check it with a pick.

*Two more board series, then an inclinometer on the links (2026-12-23,
later).* Nothing in the configs has changed yet.

* **Series 2 and 3** (`~/omts-tools/captures/grid_calib/`, `RESULTS.md`):
  * Planned for information. w2's first pose was refused by ICON's planner:
    the gripper would touch link2 in a tight fold, which my planner did not
    check. Self-collision is now part of the planner.
  * For series 3 the printer left the cell. The belief printer was moved to
    (5, 5) m in the live world only (`init_world` and the configs
    unchanged).
  * 26 views in all, fitted on the inner corners only (the sheet flares at
    the edges).
  * Fit errors: as built 12.4 px; joint zeros 3.9; + flex on joints 2 and 3,
    2.8; + link lengths 2.5. Lens distortion, the focal length and flex on
    joints 4 to 6 leave a 2.5 px floor (about 1 mm at 0.45 m).
  * Stable across models: joint5's zero, -0.94 to -1.14 deg, and a 0.6 deg
    turn of the mount. The split between joint2 and joint3 zeros, flex and
    lengths is not stable. The lengths model puts the lens 7 mm low at the
    calibration view, which the caliper rules out.
* **The inclinometer** (single axis; `~/omts-tools/captures/inclinometer/`,
  `RESULTS.md`):
  * Zeroed on the table, read lengthwise on link2's largest face, link3's
    green face and the joint5 motor's top on link4. The model's reading on
    each face comes from the visual meshes: each is level at rest within
    0.03 deg.
  * Calibration view (shoulder +3.5 N·m): joint2 +0.99 deg (actual minus
    sensed), joint3 -0.20, joint4 -0.08.
  * 15 cm further forward (shoulder -0.9 N·m): joint2 +0.54, joint3 +0.04,
    joint4 +0.05.
  * Joint2's error changes by 0.45 deg between the two poses: +0.63 deg +
    0.10 deg/N·m x shoulder load. The camera fit gave the same shape, larger:
    +1.15 + 0.17.
  * Joints 3 and 4 stay within about 0.3 deg. Which green face was read is
    still to be confirmed: the small top faces are tapered +-0.25 deg from
    the large one.
* **Open:**
  * Does joint2's error follow the load or the angle? Joint2's angle changed
    with the load (0.22 to 0.77 rad). Next: joint2 held at 0.767 with only
    joints 3 and 4 moved.
  * Joint5 (the gripper pointing down, a link5 face across its axis) and
    joint6 (the gripper level, the D415's top across), on the inclinometer.
  * Then the offsets in `b601_rs.local.cfg` (joint2, joint5) and the mount,
    and a pick to check.

*The error follows the load: the driver's flex correction, not the mount
(2026-12-23, resumed).* Captures in `~/omts-tools/captures/inclinometer/`
(`RESULTS.md`, `fold.py`, `incl_solve3.py`), `estimate_front/` and
`estimate_front2/`.

* **A third inclinometer pose settles joint2: the error follows the load.**
  * The pose: joint2 held at 0.767 as in the 15 cm pose, joints 3 and 4
    moved (the forearm folded back, the gripper level). The shoulder load
    goes from -0.9 to +3.3 N·m.
  * Readings 45.0, 60.5, 1.3 deg. The faces are the top at rest of each
    link (the owner).
  * The forearm's top is two 10 cm2 halves tilted +-0.26 deg lengthwise. A
    gauge across both reads as level; on one half it moves joint3 by about
    0.25 deg.
  * Joint2: +1.02 deg here, against +0.54 at the same angle and the lower
    load. At the calibration view, a different angle at a similar load, it
    was +0.99. All three fit +0.64 deg + 0.108 deg/N·m x shoulder load,
    within 0.03 deg.
  * Joint3: -0.43 deg + 0.063 deg/N·m x elbow load (within 0.07 deg). The
    camera fit F gave -0.47 + 0.06, by another method.
  * Joint4: about -0.1 deg. Its load was 2.1 to 2.2 N·m in all three poses,
    so its flex is untested. Today's 1.3 deg reading is near level, so it
    has two solutions; only -0.22 agrees with the other poses.
* **The joints are reported after the driver's flex correction, and the
  correction is too large.**
  * `b601_rs.local.cfg` has joint.1 and joint.2 `compliance_rad_per_nm`
    0.0033 and 0.0021 (0.189 and 0.120 deg/N·m), fitted on 2026-12-17 to
    fingertip heights.
  * The loop reports encoder - compliance x torque, so a residual of
    +0.108 and +0.063 deg/N·m (actual minus reported) means the correction
    is too large. The joints flex about 0.08 (joint2) and 0.06 (joint3)
    deg/N·m.
  * Likely, the fingertip fit put on joints 2 and 3 the sag of the links,
    the wrist and the gripper too.
  * Not yet separated: linear flex or play on joint2. Only one pose had a
    negative load. A pose at about +0.2 N·m (joint3 1.2, joint4 -0.43)
    would tell them apart, but was not taken.
* **The cube from `front` (joint1 0, folded; shoulder 1.2 N·m, elbow 7.3).**
  * The cube was on the table, measured by the owner 52 cm forward (to the
    near face, as before) and 4.5 cm right: centre (540, -45, 20) mm.
  * The estimate, as built, put it at (536.5, -47.0, 20.9): off by
    (-3.5, -2.0, +0.9) mm, 4.1 mm in all. If the 52 cm was to the centre,
    x is +16.6 mm instead.
  * The same estimate placed with the calibrated camera poses:

    | Camera pose | Error (mm) | |error| |
    |---|---|---|
    | As built | (-3.5, -2.0, +0.9) | 4.1 |
    | Inclinometer joint errors only | (-5.5, -2.0, -6.6) | 8.8 |
    | Board fit F | (-4.1, -11.9, -4.6) | 13.4 |
    | Board fit G | (-6.7, -11.5, -2.7) | 13.6 |
    | Board fit B | (-8.3, -13.3, -10.8) | 19.0 |

  * The error depends on the pose: 4 mm here, 5 to 9 mm at the stretched
    calibration view. A fixed mount or zero error would be the same at
    every pose.
  * No board fit carries over: each moves the cube 12 mm sideways. The
    board fits cannot tell joint1 from the board's turn, so the mount's
    yaw took up some of it.
  * An earlier estimate there, before the cube was measured, put the board
    fits and the inclinometer's joints 3 to 9 mm below the as-built height.
* **Planning near the printer (the same session):**
  * The printer was put back and located from the look pose
    (`open_door_bt --stop_after=locate`): (0.4413, 0.3507), yaw 89.52 deg,
    15.2 mm closer to the base than `printer.updates.pbtxt`. The live
    belief only.
  * The turn to `front` (joint1 0), planned by ICON (ANY), nearly put the
    gripper into the handle; the owner kept them apart.
  * The handle is in the planner's world: the door link's boxes, no
    exclusion rule.
  * The open fingers are where they should be. ICON writes each finger as
    -width/2 (-0.025 m with the jaws open 50 mm), and the real build's
    gripper model (`models/rebot_b601_rs_gripper`'s `_real_sdf` genrule)
    has both finger axes reversed, limits -0.0532 to 0, so -0.025 is open.
    (First read here, wrongly, from the default SDF, whose joints run 0 to
    +0.05: the open fingers crossed in the belief world. Corrected the
    same day.)
  * So the near-miss is not explained. In the model the camera came within
    2.7 to 3.4 cm of the handle's lower arm at the end of the turn and the
    gripper 3.6 cm of the door pane (joint1 alone; the planner's path was
    not logged). The owner saw the gripper, not the camera, come close.
    Candidates: the located printer pose, which carries the camera's own
    error (about 1 cm); the real gripper's shape against its collision
    model; the planner's path closer than the straight turn.
  * The D415's collision box is the bare camera (99 x 23 x 20 mm), without
    the printed clamp and the USB cable.
  * A planner `minimum_margin` of 5 cm cannot plan home: the margin also
    applies between the arm's own links, which sit closer than that when
    folded. "IK could not find a collision free configuration", link5
    among the pairs. Nothing moved.
* **Next:**
  * Add the clamp and the cable to the camera's box.
  * A margin only between the arm and the printer: a collision rule per
    pair, if the planner has one, or a larger printer collision model.
  * Refit `compliance_rad_per_nm` for joints 2 and 3 from the inclinometer,
    keep joint2's zero separate, redeploy, and check against the measured
    cube at `front` and at the calibration view.
  * Joint5 and joint6 on the inclinometer.

### 7f. The real cycle with perception

`app_config_real.yaml`: `vision.infeed_mode: perception`, the cube's
estimator registered at the start, the cube as the workpiece, the RealSense's
sensor ids. The cycle stays pick at B, release at A.

*Demo:* `omts_app --config=configs/rebot/app_config_real.yaml` on the real
arm: view, estimate, pick the cube at B, release at A.

## Before 7a's demo runs on the arm

Step 6d (the known-pose pick and release with the real part) is still open.
It needs no camera, and it shows the grasp and release work on their own, so a
failure in 7f is perception's. Run it before 7f, with the cube on its spot.

## Measurements to collect

* **The wrist mount offset** (done, 2026-12-16): in
  `configs/rebot/real_arm/realsense_mount.updates.pbtxt`, measured with the arm
  at home; the colour lens 34 mm from the front face's centre.
* **Joint1's zero is not square with the base** (seen 2026-12-16): at home
  (joint1 sensed 0.0006 rad) the arm does not point straight along the base's
  forward edge. The angle is unmeasured. Until it is, a measurement taken "at
  home, along the gripper's heading" (the wrist mount was one) is in the
  arm's frame, not the base's, and a tape measure along the base's edges
  disagrees with `root` by that angle: about 10 mm sideways per degree at the
  cube's 0.6 m. Measure the angle (the gripper's heading against the base's
  edge at home) before 7e's accuracy checks.
* The cube's spot at B and its support's height (for 6d and 7c's check).

## Open

* Hand-eye calibration: started on a checkerboard (7e, 2026-12-23). The
  camera's error is in its pose in root (the arm's joints and the mount), not
  in the depth or the intrinsics; a second series is to separate the joints.
* 848 x 480 depth through the adapter: untested.
* Switching between `perception_check_solution` and the reBot cell's D415
  build can deadlock the rollout: the old camera service holds the host ports
  (17128/17129) the new one needs, and the old resource set is retired only
  once the new camera is up. Delete the old camera's statefulset
  (`kubectl delete statefulset -n app-resources rs-perception-camera`), then
  the new camera's pod (2026-12-16).
* The RealSense estimator config needed the service's dependencies
  (`48afdb9`); with them, 7b's estimates repeat within 0.4 mm.
* Accuracy of the estimates (not just repeatability) is unmeasured; 7d and 7e
  measure it in this cell.
