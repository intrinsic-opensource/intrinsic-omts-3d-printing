# Real arm closes the printer door

Plan for closing the Core One's door with the reBot: the door-opening tree
run in reverse. Follows step 8 (`research/REAL_ARM_DOOR.md`), where the real
arm opens the door to its 90 deg stop and then picks the part. Started
2026-12-21.

## The decision

**The arm closes the door by the same grasp on the bar, swinging it back
along the opening arc.** Decided by the owner on 2026-12-21: a reverse grasp
on the bar should work, and if it does not, the handle falls off the door and
other options are tried then (below, "If the handle comes off").

This relaxes the **pull only** rule the door work has kept so far
(`src/behaviors/open_door.py`, `research/HANDOFF.md` 5f,
`models/printer/doorHandle/README.md`): every point of a turning door moves
along the pane's normal, so closing pushes the bar towards the pane, through
the printed arms and the stock handle's strip. The handle's README puts a
glued handle's peel at a 10-15 N push; whether this printer's stock handle is
glued or screwed is not known. The rule becomes:

* **Pull to open, push only to close, and only along the closing arc,** from
  the 90 deg stop down to the release angle. Never lift the bar, never press
  the closed door, never push anywhere else.

## What helps

* **The magnet closes the last part.** In 8e the door shut on release from
  12 deg; at 12 deg it pulled with about 5-7 N at the bar. The arm releases
  short of closed (`door.close_release_deg`, 20 deg; C0: it shuts from
  anywhere in 20-40 deg) and
  never presses the door into its seat.
* **The swing itself needs little force** (closing by hand is easy). The
  unknown is breaking the door out of its stable 90 deg position.
* **Every pose already exists.** The closing grasp is the opening's last
  waypoint (square to the door at -87 deg to the radius, clear of the stock
  handle's rail), its pre-grasp is the opening's retreat, and the swing runs
  the same waypoints backwards. All of them were reached by the real arm in
  8f.

## Differences from opening

| | Opening | Closing |
| --- | --- | --- |
| Door at the start | closed; operator says so (`--door_is_closed`) | at its 90 deg stop; operator says so (`--door_is_open`); no sensor |
| Printer pose | located from the marker on the closed door | not located: at 90 deg the marker faces sideways. The belief printer pose is used (the opening run's locate on the same deployment, or the tape pose, which the located pose matches within 1 cm since the marker fix) |
| Arc frames | `generate_arc_frames` from the grip point at 0 deg | the same skill call, made with the belief door set to 0 deg for the call and back to 90 deg after (belief writes only, the arm at rest), so the frames are exactly the opening's |
| Pre-grasp, grasp | `door_arc_pregrasp`, `door_arc_grasp` | `door_arc_retreat`, `door_arc_wp_35` (90 deg) |
| Swing | `wp_00` .. `wp_35` (2.5 to 90 deg) | `wp_34` .. `wp_07` (87.5 down to 20 deg), the waypoints in reverse |
| Force on the bar | pulled, taken by the jaws' pads | pushed, through a 0.45 N·m grip: the bar may slide deeper between the jaws until it meets them |
| Ends near | the 90 deg stop | 20 deg, clear of the wrist-over-base singularity of the closed grasp (joint5 about 0 there: releasing at 0 deg fails the retreat in sim, C2) |
| After the release | the door stays at its stop | the door keeps moving (the magnet); the back-off goes along tool -Z, away from it |
| Belief door after | the angle reached | the release angle (the magnet then closes it, unseen: no sensor, so the belief does not guess) |
| Simulation | Gazebo's door swings to its stop | no magnet: the sim config releases at 20 deg too, so Gazebo's door stays near 19 deg; no push damage, no 90 deg detent |

## Design (defaults, open to change)

* **One module, two directions.** `src/behaviors/open_door.py` gains
  `build_close_door_tree`, sharing the helpers (approach, back-off, give-up,
  belief writes, home); a CLI `tools/printer/close_door_bt` mirrors
  `open_door_bt` (`--door_is_open`, `--allow_real`, `--speed_scale`,
  `--stop_after`, `--no_run`, `--dump`).
* **The tree,** in order:
  1. Open the jaws (`door.open_width_m`, from ICON's setpoint).
  2. Write the belief door 0 deg, generate the arc frames, write the belief
     door 90 deg (all `update_world`, in a Sequence, before any move).
  3. Move to `door_arc_retreat` (ANY, fully checked).
  4. Approach `door_arc_wp_35` along the tool's +Z in one blended JOINT move
     (as the opening's approach), close on the bar.
  5. The swing: one blended JOINT move through `wp_34` .. `wp_k` (the
     waypoint at `close_release_deg`), as a Branch on its preplan; if the
     preplan fails, release, back off and home, the door untouched. No
     shorter fallbacks: a half-closed door helps nothing.
  6. Release, back off `approach_offset_m` along tool -Z, home. The belief
     door was written at the release angle after the swing (best effort);
     it is not set to 0: whether the magnet shut the door is not sensed.
* **Stop points** like the opening's: `approach` (to the grasp at 90 deg
  with the jaws open, then back off and home) and `swing` (the whole tree),
  plus the CLI's `--release_deg` to end the push early (for the short push,
  C4: `--release_deg 80`).
* **Config:** `door.close_release_deg` (20 in both configs; a multiple of
  the waypoint step, in [0, target)). The 36 waypoints make it `wp_07`. No
  upper cap in the config (C4 needs 80), but the release angle stays in the
  belief world and a belief door at 30 deg blocks home (C2): 20 is the
  largest tested release that lets the arm go home.
* **Tests:** the close tree's order (belief writes before any move, frames
  in reverse, the swing ending at the release waypoint, no lift: the swing
  frames keep the grip's height), the config bounds, the CLI's refusal on a
  real deployment without `--door_is_open --allow_real`.
* **Docs:** the pull-only rule restated as above in `open_door.py`,
  `HANDOFF.md` 5f and the handle's README.

## Steps

Each step ends in a demo. Real-arm steps need the owner at the E-stop.

* **C0, by hand (nothing moves). Done (2026-12-21).** Released by hand
  anywhere between 20 and 40 deg, the door shuts by itself. The release is
  20 deg (C2 explains why not higher).
* **C1, code and tests. Done (2026-12-21).** The close tree, the CLI, the
  config, unit tests, the rule restated. *Demo:* `bazel test //tests/...` passes, and
  `close_door_bt --no_run --dump` prints the tree.
* **C2, Gazebo. Done (2026-12-21).** `demo_open_door.sh 90` (Gazebo
  89.7 deg), then `close_door_bt` in the real cell's layout (speed scale 1):
  * `--stop_after approach`: passes; the jaws reach the bar at 90 deg and
    back off, the door untouched.
  * Release at 0 deg (the first sim config): the swing pushes Gazebo's door
    to 0.2 deg, then the 6 cm retreat along tool -Z cannot be planned
    (FinePathIK: joint1 0.23/joint5 0.55 against -0.55/-0.24). The release
    pose has joint5 at 0.003: the wrist-over-base singularity. The arm stays
    there; the next sim reset then holds Gazebo's door at 2.5 deg against
    it, so send the arm home before resetting.
  * Release at 10 deg: passes; Gazebo's door coasts on to 4.9 deg.
  * Release at 20 deg: passes; Gazebo 18.6 deg, the arm home. The whole
    close takes about 30 s.
  * Release at 30 deg: swing, release and retreat pass; home is refused
    (IK: `gripper_end` against `printer.door_link` at home, joint1 -90 deg)
    because the belief door is left at 30 deg. On the real cell the magnet
    would have shut it, but the belief does not know that.
  * So both configs release at 20 deg (the owner's choice): inside C0's
    range, a 70 deg push. Logs: `~/omts-tools/door_sim/c2_*.log`.
* **C3, real: approach at 90 deg.** `--stop_after approach` after an opening
  run: the jaws open around the bar at its 90 deg position, back off, home.
  *Demo:* the arm reaches the grasp and leaves the bar untouched (watch the
  bar's turn: it spins freely and was left wherever the opening released
  it).
* **C4, real: a short push.** `--release_deg 80`: grip and push 90 to 80
  deg, release, back off,
  home, speed scale 0.25, torques logged. *Demo:* the door moved about 10
  deg and the handle is still on; the push's load on joint1 and joint5.
* **C5, real: the full close. Done (2026-12-21), C3 and C4 skipped (the
  owner's call).** The door opened by hand to its stop, then
  `close_door_bt --config=configs/rebot/app_config_real.yaml --door_is_open
  --allow_real --speed_scale 0.5`: exit 0 in 57 s, released at 20 deg, the
  magnet shut the door fully, the handle stayed on, the arm home, ICON still
  enabled. Peak |torque| (ICON status at 20 Hz,
  `~/omts-tools/door_sim/real_close1_torques.csv`): j1 1.72, j2 10.96, j3
  8.95, j4 2.82, j5 1.13, j6 0.42 N·m; the jaw motor's load between -22.8
  (holding the bar, near its stall at about -25) and +30.9. The push barely
  loads joint1 and joint5, the joints the plan worried about; joint2 is as in
  the pick runs (11-13 N·m).
* **C6, the cell. Done as a sequence (2026-12-21); one tree still to do.**
  Open, pick, close, one after the other (the script used for 8g, extended
  with `close_door_bt`), then as one tree with the door-then-pick
  follow-up. *Demo:* the printer closed again after the part is out.
  * **First try: ICON faulted on the opening's "close on the handle".** The
    jaw move (`ai.intrinsic.move_gripper_joints`) began at the bar with the
    jaws open; ICON's log: setpoint velocity 0.00916 against the claw's limit
    0.00894, and the safety action failed on the same check, so ICON went
    FAULTED. The arm held its pose (the closed door's grasp, joint5 0.002).
    The cause, most likely: the close run before had released the bar with
    `open_icon_jaws`, which writes the belief fingers at the sensed width
    (49.4 mm, the jaws stopped short under a -10 load) while ICON's setpoint
    stayed at 50 mm; `move_gripper_joints` plans from the belief, so its
    first setpoint jumped about 0.3 mm per finger in one cycle. Not seen
    before because the door-then-pick runs had a jaw cycle first (dropped
    for this run). After a jaw cycle the setpoint and the sensed width agree
    within 0.03 mm.
  * **Recovery:** `inctl icon clear-faults` (both parts enabled again); a
    plain move home was refused at planning (the jaws around the bar, no
    gripper/handle exclusion); the door tree's own back-off
    (`build_back_off_grasp_task`, the approach's points in reverse, contact
    allowed) and home, at 0.5, from a scratch tree, after checking the tool
    stood at `door_arc_grasp` (0.9 mm); then a jaw cycle 40/50 mm: fine.
  * **Second try: passes,** with a jaw cycle (40, then 50 mm, through
    `open_icon_jaws`) before each tree: home and jaws 15 s, door open 61 s
    (belief 90), jaws and pick 82 s (dropped at A), jaws and close 47 s
    (released at 20 deg); 3 min 36 s in all. The magnet shut the door, the
    handle stayed on, and the dropped cube was clear of the closing door.
    Peak |torque| over the sequence: j1 1.55, j2 12.58, j3 10.23, j4 3.04,
    j5 1.14, j6 0.45 N·m (`~/omts-tools/door_sim/c6_173141_*`).
  * **Reruns with the jaw cycle only at the start: both fail.**
    * 17:38: the door opened (belief 90), then the release at 90 deg
      (`open_icon_jaws`) failed NOT_REACHED, "43.1 mm apart, not 50.0": the
      jaws had closed on the handle at 30.6 mm (16 mm in the passing run)
      and on opening stalled at 43.2 mm at load -25 (the cap) for about 5 s,
      then freed. The owner found the handle at its right position before
      and after; cause not known. Recovery: a relative 6 cm retreat along
      tool -Z (contact allowed), home (the tool stood 11.5 mm off
      `door_arc_wp_35`, so not the back-off to that frame).
    * 17:42: the door opened (belief 90), then ICON FAULTED 18 s into the
      pick, at the view pose: `move_gripper_joints` (the pick's first jaw
      move), setpoint velocity 0.00905 against 0.00894, the jaws at 49.6 mm
      after the door's release. The arm held; `inctl icon clear-faults`, a
      plain move home, then a jaw cycle: 40 mm stopped at 41.9 mm at load
      +24..26 (the morning's cycles reached 39.7-40.4 at 6-12): check the
      jaws (free by hand? a power cycle cleared a dragging jaw motor before)
      before the next run.
    * Logs: `~/omts-tools/door_sim/c6_173809_*`, `c6_174249_*`.
  * **2026-12-22: every jaw move through `point_to_point_move`
    (`ai.omts.move_icon_jaws`).**
    * *The setpoint record is a race* (commit effba3f): on the real
      deployment ICON keeps the belief fingers at the sensed width. A direct
      write of -0.025 per finger read back -0.025 at once and -0.02477 (the
      sensed value) 0.2 s later. `ai.intrinsic.move_gripper_joints` plans
      from `gripper_object.JointPositions()` (`move_gripper_joints.cc`), so
      it starts at ICON's setpoint only if it reads the belief before ICON
      overwrites it, as strang_prototype_icon's notes warn
      (`research/cube_pick_place/HANDOFF.md`, 2026-12-10). ICON does not
      jump a gap in one cycle: it catches up at the jaws' full system speed
      and overshoots it by about 1.5 % (9.05 against 8.94 mm/s), so any gap
      the tracker must chase faults; 0.03 mm (after an unloaded jaw cycle)
      did not.
    * *Reproduced without C6* (10:33-10:37, arm at rest, the 40 mm cube
      held between the pads; logs `~/omts-tools/door_sim/oldrepro_*` and
      `newrepro_*`): on the effba3f build, a point_to_point_move close onto
      the cube (setpoint 36.00, sensed 41.36-41.38) then
      `move_gripper_joints` open to 50:
      * with `sync_icon_jaws` just before it: no fault, the setpoint ramped
        from 36.00 at the planned 13 mm/s of width (the sync won the race);
      * without it (C6's path before effba3f): ICON faulted ("Safety Action
        for one or more Parts failed"), the setpoint chasing the 5.4 mm gap
        at 5, 10, 16 mm/s of width in 40 ms; cleared with clear-faults.

      On the 33c9184 build (`move_icon_jaws` only), 3 cycles of close onto
      the cube and open to 50 through `IconJawsGripper` (C6's tasks): no
      fault; each open started at the setpoint (36.02-36.06, sensed
      41.30-41.38) and ramped from 1-3 mm/s.
    * *Measured with the 40 mm cube* (owner holding it between the pads,
      all moves through point_to_point_move, 3 cycles, ICON enabled
      throughout; widths in ICON's map; gap = setpoint - sensed):
      before, after a free open to 50 that morning: 50.00 / 49.53, +0.47 mm
      (short, the motor pushing at load -11.5, not moving); gripping (close
      to 36): 36.00 / 41.18-41.93, -5.2 to -5.9 mm (the setpoint inside the
      cube, load 25-28, the grip); opened from the cube to 50: 50.05-50.07,
      -0.05 to -0.07 mm (just past). Where the claw parks after a move
      varies, so any move_gripper_joints after any jaw move risks the fault.
      Log: `~/omts-tools/door_sim/cubegrip_101420_icon.csv` (50 Hz,
      `~/omts-tools/door_sim/icon_log.py`: setpoint, sensed position,
      velocity and torque per joint and finger, and `jaw_gap_mm`).
    * *The fix:* `ai.omts.move_icon_jaws` (`skills/gripper/move_icon_jaws.py`,
      `open_icon_jaws` renamed): ICON's point_to_point_move, which starts
      from ICON's setpoint, for every jaw move; `may_stop_short` skips the
      width check for a close onto a part. It writes nothing to the belief
      world. `IconJawsGripper` opens and closes through it;
      move_gripper_joints and `sync_icon_jaws` are gone from the real build.
      Lost: move_gripper_joints' collision check of the fingers' goal, which
      excluded the held part or handle anyway.
    * *The friction behind the parking* (the owner's hand check, arm off:
      an even, moderate effort over the whole range, much less than the
      stiffness felt on 2026-12-21 with the solution stopped): the library's
      claw loop is a spring, kp 8 N·m/rad, capped at the grip 0.45 N·m,
      against a static breakaway of 0.3-0.4 N·m (`b601_cube.cfg`), so the
      claw parks wherever the spring's push drops under it, up to about
      0.04 rad (0.8 mm of width) off its setpoint. The stiffness of
      2026-12-21 (stronger, gone after a power cycle, the 41.9 mm stall at
      the grip in free air that evening) is a different, unexplained state,
      both times after a stall at the cap; if it comes back, `chain_cli
      monitor` with the solution stopped, before the power cycle.
    * The plan as written the day before (superseded):
    * *The fault:* `ai.intrinsic.move_gripper_joints` plans from the belief
      fingers, ICON tracks from its own last setpoint. `open_icon_jaws`
      (`skills/gripper/open_icon_jaws.py`, `execute`) writes the belief
      fingers from `position_sensed`. Opened against a load (the bar between
      the jaws, the drag after a stall) the jaws stop short of the setpoint
      (49.4-49.6 mm sensed for 50 commanded), so the next
      `move_gripper_joints` starts about 0.2-0.3 mm per finger away from
      ICON's setpoint, its first setpoint jumps, breaks the claws' velocity
      limit (0.00894) and ICON's safety action fails on the same check:
      FAULTED. Three times today (C6 first try at the door's grasp, the
      17:42 rerun at the pick's first jaw move); never after a jaw cycle,
      which leaves sensed and setpoint within 0.03 mm.
    * *The fix:* in `open_icon_jaws.execute`, write the belief fingers from
      `position_commanded_last_cycle` (ICON's setpoint) instead of
      `position_sensed`; keep the width check and `sensed_width_m` on the
      sensed values. When the jaws stall short (NOT_REACHED) the belief then
      shows them wider than they are, which only makes the plans more
      careful, and the skill fails anyway. Update the module docstring and
      the `IconJaws` adapter's docstring (`src/hardware/gripper.py`).
    * *Test:* `tests/unit/test_open_icon_jaws.py`: a fake status with
      commanded != sensed; the world update gets the commanded values, the
      result and the NOT_REACHED check the sensed ones.
    * *Demo:* `bazel test //tests/...`; then on the real arm (redeploy,
      E-stop ready) a jaw check, and C6 with the jaw cycle only at the start
      (`c6_cycle.sh`); `inctl icon status` stays ENABLED throughout.
    * *Not covered by the fix:* the 17:38 release stall at 43 mm (the
      handle in the jaws at 30.6 mm), and the evening's 41.9 mm stall at
      the jaw check: watch the jaw width and load in the torque log.
  * **2026-12-23: C6 with no jaw cycle at all, passes after five fixes on
    the way.** The sequence script is the same, with every jaw move through
    `point_to_point_move` and no jaw cycle before any tree. Logs:
    `~/omts-tools/door_sim/c6_*`, `c6a_161545_*`.
    * *First, the pick only up to the grasp:* the door opened (located
      (442.1, 350.4) mm), then `omts_app`'s own tree cut before "Close
      Gripper (Grasp Part)" and the move home. The arm held the grasp, jaws
      open around the cube; the owner checked it, then the arm backed out
      to the pre-grasp and went home.
    * *The 10 cm post-grasp lift does not plan from the bed.* The jaws
      closed and the part was attached, then "IK could not find a collision
      free configuration": every solution of the lifted pose put link4 into
      the safe box's top. 6df9c27 had tried the lift in Gazebo from A only.
      From that grasp, `kin.py` against the safe box's boxes gives link4
      4.8 cm clear at the grasp, 1.1 cm at a 4 cm lift, contact at 8 cm.
      `cycle.post_grasp_lift_meters` is now 0.04. Recovery: open the jaws,
      detach the cube, back to the pre-grasp (LINEAR), home.
    * *ICON faulted on comm loss* ("joint2: no acknowledgement for 25
      exchanges"), with the arm at home. The cause was a loose wire. A power
      cycle did not bring the motors back for `clear-faults`; stopping and
      redeploying the solution did.
    * *The swing did not plan with the printer turned 1.8 deg.* The printer
      had been bumped and was located at (439.8, 357.1) mm, yaw 87.92 deg.
      The arm grasped the bar, the 90 deg swing's preplan failed, and the
      tree released, backed off and went home. The locate puts the arc on
      the moved door, but not every waypoint is in reach there. At yaw
      88.70 deg the swing planned; at 89.5 to 89.7 it always did today.
      One more opening, at yaw 89.73 deg, was refused at the approach
      (`door_arc_grasp`, no IK at all). It planned on the next run, as in
      8f run 1: the IK at this grasp is marginal.
    * *The grip lost to the stuck cube.* At 0.45 N·m the part stayed on the
      bed. At 0.8 N·m (`configs/rebot/real_arm/b601_grip_heavy.cfg`, the
      library's `b601_heavy` profile, envelope 1.5 N·m) the jaw check held
      the cube at 44.8 on ICON's finger scale (44.7 expected) and reopened
      to 50.0 mm, ICON enabled. The cycle's lift pulled joint2 from -10.6 to
      -18.7 N·m against its 20 N·m cap. After 0.5 s the jaws snapped to
      their 36 mm setpoint: the cube slipped out. The tree checks nothing,
      so it went on to A empty and reported success. Pulling a part off the
      bed is limited by the shoulder as well as the grip.
    * *An 8 mm cube shift blocked the pre-grasp.* The cube was estimated at
      (367.6, 341.7) mm against 365.6 to 366.3, 349.3 to 349.6 for the grasps
      that planned. Every IK solution of the pre-grasp put link3 into the
      safe box. Moved back by the owner, it planned.
    * *Pass (17:28:05):* the cube loose on the bed, 0.8 N·m grip, 4 cm
      lift, 3 min 26 s home to home, ICON enabled throughout. The jaws held
      the bar at 15.7 mm for 22 s (open), the cube at 38.9 mm for 23 s
      (lift, A, release), the bar at 16.2 mm for 17 s (close, released at 20
      deg). Peak |torque|: j1 1.75, j2 12.88, j3 10.12, j4 3.16, j5 1.37, j6
      0.41 N·m, the jaws 49 on ICON's scale.
    * *Open:*
      * whether the part is still in the jaws after the lift (the jaw width
        against the setpoint would tell);
      * freeing a stuck part before lifting it;
      * the reach margins: the swing's waypoints against the printer's yaw,
        the pre-grasp against the cube's place on the bed;
      * the fingers crossed in the belief world whenever the jaws are open
        (REAL_ARM_PERCEPTION.md 7e).

## Risks

* **The handle comes off** (decided as an acceptable outcome; below).
* **Breaking out of the 90 deg stop** may need more force than the swing; at
  the start of the push the 0.45 N·m grip may slip on the bar instead. C4
  shows it.
* **The push path through the jaws:** if the bar slides between the jaws
  until it meets their inner faces, the arm pushes through the gripper's
  body; the jaws' stall and ICON's push at the cap (REAL_ARM_DOOR.md, "the
  part with the door open") stay a risk at the release.
* **The singularity near closed:** at 0 deg it fails the retreat (C2); the
  swing now ends at 20 deg, clear of it.
* **The belief door at the release angle:** at 30 deg it blocks home (C2);
  20 deg passes, the margin between them is not known.
* **Door and belief out of step after a failure:** a failed swing leaves the
  door anywhere between 90 deg and the release angle with the belief at 90.
  As for the opening, release, back off, home, then the owner closes or
  re-opens the door by hand before the next run.
* **The bar's turn at 90 deg** is not modelled (the bar spins freely on its
  core). How the bar sits in the jaws matters: with the handle mounted wide
  face towards the robot the grip loaded joint1 and joint5 more (8e), and in
  one 8f run the handle came off the door.

## If the handle comes off

Stop, release, back off and home; reattach the handle. Other options then:

* **Push the pane, not the bar:** the closed jaws (or a printed pad) against
  the pane's outer face near its free edge, along the same arc, no grasp.
  The handle carries nothing; the pane takes a point load; it needs new
  contact poses and a gripper-door exclusion for the contact moves only.
* **A stronger handle mount** (screwed instead of glued, or a clamp around
  the strip), keeping the reverse grasp.
* **Measure the push** (a luggage scale on the bar from the 90 deg stop and
  mid-swing) to compare with the 10-15 N peel estimate before retrying.
