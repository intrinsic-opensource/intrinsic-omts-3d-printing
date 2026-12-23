# From the printer's G-code to a model, and the skills that report it (`tools/printer/`)

Goal: while a print runs, know what it deposits (shape, supports, bed
position), to train a pose model for the finished part. The printer is the only
part guaranteed to be in the system, so everything starts from what the printer
receives. Plan and status: `research/PRINTER_SERVICE_HANDOFF.md`.

| Tool | Target | What it does |
| :--- | :--- | :--- |
| `mock_printer` | `python3 tools/mock_printer/mock_printer.py` | A disposable fake PrusaLink printer with a live screen. [README](../mock_printer/README.md). |
| `gcode_to_stl.py` | `//tools/printer:gcode_to_stl` | G-code or bgcode to a compound STL. The PrusaLink service runs it on every new job; also usable by hand. |
| `printer_skills` | `//tools/printer:printer_skills` | Runs the printer skills through the Executive (no robot motion); `--mode=monitor` is a live screen of both read skills; `--mode=lower-bed` lowers a finished print's bed to the service's unload height. |
| `setup_printer` | `//tools/printer:setup_printer` | Registers a printer: asks for its address and PrusaLink login (password not echoed), checks it, saves a profile (`~/.config/omts/printers/<name>.json`, mode 0600), gives it its own door marker id and writes the marker as an exact-size PDF with a 100 mm scale bar: 74 mm by default, the size the door handle's 100 mm marker plate holds (design G; the label with its white quiet zone is 99.2 mm, cut on its outer edge and stuck aligned to the plate's edges: the plate is the template). `list`, `remove`, `measure` (only a calipers check of the printed black square, 74.0 +- 0.3 mm). The solution reads the folder when it is built and adds one service instance per printer. Only the mock printer has been tried. |
| `watch_printers_bt` | `//tools/printer:watch_printers_bt` | Reads every registered printer's status (one `read_printer_status` call each), lowers a finished print's bed when the service has an unload height (`lower_printer_bed`), and, for the first connected, finished, cool one with a new job, finds that printer's own marker and opens the door (simulation only). `--report`, `--stop`. |

## Several printers: register, deploy, watch (simulation and mock printers only)

```bash
bazel run //tools/printer:setup_printer                    # once per printer
bazel run //tools/printer:setup_printer -- list
bazel run //:rebot_solution -c opt -- --address=localhost:17080   # reads the folder
bazel run //tools/printer:watch_printers_bt -- --no_run     # the tree, no run
bazel run //tools/printer:watch_printers_bt                 # until Ctrl-C
bazel run //tools/printer:watch_printers_bt -- --report     # what each printer's nodes did
bazel run //tools/printer:watch_printers_bt -- --stop       # cancel a running watch
```

The folder is `~/.config/omts/printers`, or `--repo_env=OMTS_PRINTERS_DIR=<folder>`
for both the deploy and (as `--profile_dir`) the tools. The deploy copies the
folder into the solution: deploy again after adding, changing or removing a
printer. Each printer is a service instance `printer_<name>`; the watch tool
refuses to start if the deployed solution lacks one. A profile that cannot be
used (an old format, a duplicate marker id) makes the instance configs fail
with its file name, and nothing else. With nothing registered the solution
keeps its one `prusalink` instance (`--//:printer_*` flags, or the mock). With
the mock on another machine than the cluster, use the address the pod can
reach (`10.42.0.1` for the host of a k3s pod). Only the door is wired in: close
it by hand before the next unload. Design and results: `research/HANDOFF.md`
5f.12.

## Door

In simulation, and on the real arm with `--allow_real` (the real runs:
[`research/REAL_ARM.md`](../../research/REAL_ARM.md#4-door-open-and-close),
`research/REBOT_OMTS_APP.md` "Run on the real arm"). `open_door_bt` plans from
the closed door; `close_door_bt` (`//tools/printer:close_door_bt`) closes it
from its 90 deg stop, the opening's arc in reverse, and lets go at
`door.close_release_deg`. Make sure the door is where the tool starts from. To run everything directly:

```bash
tools/printer/demo_open_door.sh [target_deg]     # default 90, in (0, 90]
```

Environment: `ADDRESS` (default `localhost:17080`), `GZ_PARTITION`
(`intrinsic_sim`), `GZ_IP` (`10.42.0.1`), `TOL_DEG` (2, in [0, 20]: how far
below the target still counts as reached; passed to `open_door_bt` as
`--reach_tol_deg`), `STOP_AFTER` (`swing`, or `locate` or `approach`:
`open_door_bt`'s `--stop_after`, after which the door's angle is only
reported) and `NO_GUI=1` (do not start a Gazebo GUI; the script
closes only the GUI it started on an earlier run, if that pid still runs
`gz sim -g` and leads its process group, and warns about any other one). It
needs the `gz` CLI and `kubectl`. Its exit codes:

| Code | Meaning |
| :--- | :--- |
| 0 | `open_door_bt` exited 0 and Gazebo's last door angle is within `TOL_DEG` of the target |
| 1 | the deploy, build or simulation reset failed, or `open_door_bt`'s tree failed |
| 2 | the target, `TOL_DEG` or `STOP_AFTER` is invalid (checked before anything else) |
| 3, 4, 6 | `open_door_bt`'s (below) |
| 5 | after a full swing, Gazebo's last door angle is below the target minus `TOL_DEG`, or was not recorded |

The arm reads the ArUco marker on the door handle's plate and grips the
handle's turning bar (design G, `models/printer/doorHandle/`;
blue-green in the simulation, the marker black and white), which stands 0.10 m
beyond the door's free edge, and pulls the door open in one blended JOINT
motion. **Never press, never lift:** the arm never presses the closed door,
never lifts the bar, never brushes the marker plate, and never touches the
door again once it has let go of it (on the real door a push loads the pane's
edge and the stock handle's flange, and a lift slides the printed rail up off
the strip; the simulation cannot show that). Pull to open, push only to
close, and only along the closing arc. Two tools close the door with the arm,
each guiding the held bar, level, along the door's arc and letting go before
closed: `close_door_bt` (the real arm; lets go at `door.close_release_deg`,
20 deg, and the magnet shuts the rest) and `unload_printer` (below, in
simulation; lets go at about 6 deg, and the self-closing hinge shuts the
rest). Results in simulation: `research/HANDOFF.md` 5f.13 (with
E rev 3, 2026-12-08, default target 130 deg: Gazebo door 129.44 deg, exit 0). With the earlier D handle
(target 135) the door went from 3 to 133 deg in 9.7 s. Each swing is
preplanned first; when the target cannot be planned the tree falls back to a
shorter arc (115, then 90 and 60 deg; with the D handle, asked for 170 deg,
it opened to 112.9 deg and exited 3). The arm's reach ends near 145 deg. A straight Cartesian
(`LINEAR`) swing would stop near 60 deg, where the gripper passes over the
arm's base axis (`research/HANDOFF.md` 5f.8). The demo deploys the real cell's layout
(`--//models/printer:layout=real_cell`, with `bed=mockup` and
`collision=safe_box`, as the real build): the printer anchored to
`rebot_ground` beside the arm where the real one stands, and the real arm's
`home` turned left. Since the door was measured (2026-12-18) the target is the
door's 90 deg stop, with a 60 deg fallback
([`research/REAL_ARM.md`](../../research/REAL_ARM.md#4-door-open-and-close));
the door-test layout (d 0.80) has no look poses any more.

### The behavior is built from skills

`tools/printer/open_door_bt` runs one Behavior Tree built only from installed
skills (`src/behaviors/open_door.py`; parameters in the `door:` section of
`configs/rebot/app_config.yaml`), so the behavior can be rebuilt in a real
Intrinsic solution (Flowstate) without custom scripts. Every step is a skill
call; the only other node is a short sleep (a PythonScript) the pinch gripper
adapter adds after each gripper command. All geometry comes from one
generic skill, `ai.omts.generate_arc_frames` (`skills/motion/`), which writes
the tool frames for swinging a grip point about a pivot into the world.

| Step | Skill |
| :--- | :--- |
| Open the gripper | `ai.intrinsic.control_pinch_gripper` (before any move) |
| Look and find the printer | A Fallback over the look poses (`door.look_joints`, then the 2 `door.look_joints_fallbacks`, solved for the real cell's layout): `ai.intrinsic.move_robot` (joint target, fully collision checked), `ai.omts.detect_aruco_markers`, then `ai.intrinsic.update_world` (printer pose from the blackboard). A failed try writes nothing and falls to the next pose; none locating the printer fails the tree before any approach |
| Arc frames | `ai.omts.generate_arc_frames` (pivot `door_hinge_axis`, grip `handle_grip`, radial from the robot, -130 deg, 52 waypoints) |
| Pre-grasp, grasp, close | `ai.intrinsic.move_robot` (pre-grasp fully checked; grasp with gripper vs `printer/crank_handle` excluded), `control_pinch_gripper` |
| Swing | One Selector, longest swing first (90, 60 deg in `configs/rebot/app_config.yaml`): `ai.intrinsic.preplan_motion` plans the swing (moves nothing); if the preplan passes (a close proxy for `move_robot`'s own plan; any preplan error counts as "cannot be planned"), `move_robot` (blended JOINT through the arc frames), then `update_world` sets the belief door joint (best effort); if that `move_robot` fails, release, back off and fail; if the preplan fails, try the next shorter one; none plans: release, back off and fail |
| Release, retreat | `control_pinch_gripper`, `move_robot` (6 cm back along the tool) |
| Home | With `door.home_joint_configuration`: `move_robot` to it, fully checked, also on every release-and-fail path |

Tools:

* `open_door_bt` (`--target_deg N`; `--dump=PATH` writes the tree without
  running it, but still needs a deployment to read the installed skills;
  `--no_run` prints its outline; `--stop_after=locate|approach` runs the
  tree cut short, after locating the printer or after the approach to the
  grasp with the jaws open, then back off and home, without a door report;
  `--speed_scale S` overrides `robot.speed_scale`, in (0, 1], every move at
  that fraction of the arm's velocity and acceleration limits). Two tolerances: `--closed_tol_deg`
  (default 2, at most 5) is how far from 0 deg still counts as closed before
  the run; `--reach_tol_deg` (default 2, at most 20; `--tolerance_deg` is a
  deprecated alias) is how far below the target still counts as reached after
  it. NaN, infinite, negative or larger values exit 2 before connecting.
  In simulation it checks before a run that the belief door joint and
  Gazebo's door (the simulation oracle, read with the `gz` CLI and the `GZ_*`
  environment) are closed; if Gazebo cannot be read it runs only with
  `--door_is_closed`. On a non-simulated deployment it refuses unless given
  `--allow_real --door_is_closed`: a real printer has no door sensor, so the
  angle cannot be measured and only the operator can make sure the door is
  closed. With both flags it writes the belief door joint closed before the
  run (a belief-world write, nothing moves), since the previous run's
  `update_world` left the belief at the commanded angle. After the run it
  prints the belief door angle against the target and, in simulation,
  Gazebo's, and says which one the exit code comes from: in simulation
  Gazebo's measured angle when it can be read (else the belief), with a
  separate "Belief not updated" line when the belief differs from Gazebo by
  more than `--reach_tol_deg`; on a real cell the belief, which is the
  commanded angle, not a measurement. Exit codes:

  | Code | Meaning |
  | :--- | :--- |
  | 0 | the door reached the target within `--reach_tol_deg` |
  | 1 | the tree failed |
  | 2 | invalid flags (checked before connecting) |
  | 3 | the tree succeeded but the door stopped below the target minus `--reach_tol_deg` (a shorter fallback arc ran, or the door did not follow) |
  | 4 | refused before running (door not closed, Gazebo unreadable, or a real cell without both opt-in flags) |
  | 6 | setup failed before anything moved (config without a `door` section, connection, tree build, printer or door joint missing) |
* `sync_door` (simulation only): Gazebo's door angle and the bar's
  `crank_pivot` angle into the belief world, for a live RViz. It writes
  whenever Gazebo differs from the current belief, so the tree's own
  `update_world` of the planned angle is put back to what Gazebo shows; a
  write that fails (racing the tree's world lock) is retried on the next
  message. `--rate_hz`, `--min_change_deg`, `--duration` (also holds when
  Gazebo sends nothing).
* `control_door` (`--action status|open|close|set`, default `status`;
  `--angle` in radians or `--theta_deg`, `--reset_sim`). `status` prints the
  belief door joint and its angle in degrees. `open`, `close` and `set` write
  the belief door joint and are refused on a non-simulated deployment; `set`
  needs exactly one of `--angle` and `--theta_deg` (there is no default
  angle); NaN and angles outside the hinge limits are rejected (exit 2,
  before connecting).

After a cancelled run none of the tree's release or back-off steps run; the
recovery is in the module docstring of `src/behaviors/open_door.py` ("After a
cancelled run").

Design and results: `research/HANDOFF.md` 5f.

### Real camera: what blocks a real grasp

Everything above runs in simulation only. **The detection code
(`ai.omts.detect_aruco_markers`) is ready for a real camera with caveats; the
whole chain is not ready for a real grasp.** Nothing has run on hardware; the
numbers are offline and from synthetic images, and the only non-synthetic image
so far is Gazebo's render (incidence 15.7 deg, printer found within 2.5 mm).

What the skill now does with what a real driver can produce: an image that is
not 8-bit, is empty, or whose size disagrees with the intrinsics fails with a
coded error (2002) instead of a wrong pose or a raw exception; a marker seen
twice (2004); a wrong sensor name fails before the capture and lists the names
(2001); thresholds that are NaN or negative are rejected (2001); "not found"
(2003) reports the image's brightness and the share of saturated and black
pixels. Intrinsic's ROS camera service accepts mono8, rgb8 and rgba8 (bgr8
fails, giving 2002) and undistorts by default; the channel order does not
matter here (the grey image is the mean of the channels).

**Blockers outside the code.** Each is worth a few mm at the handle. The open
gripper's side clearance at the grasp is small: 7.5 mm to the printer's wall
with the old D handle (computed from the simulation's boxes, not re-run for
G); design G's CAD check gives 14.9 mm to the handle's rail and arms, 17.7 mm
to the marker plate and 39 mm to the frame at the closed door, and a grasp
zone of +-10 mm sideways (design G):

| # | Blocker | Status | Detail and what to do |
| --- | --- | --- | --- |
| 1 | Hand-eye calibration | Not done | The camera mount in `configs/rebot/orbbec_gemini.updates.pbtxt` is our own choice, not calibrated: a 0.5 deg error is 4.0 mm at the handle. Run the calibration (HANDOFF step 3d); `tools/calibration` is UR-specific by default and accepts up to 20 mm / 5 deg. |
| 2 | Marker on the real handle | Not measured | The marker is on the handle's plate (design G), 0.18 m from the bar: its pose follows the printed gizmo (x +-1.0, y +-0.5, z +-0.6 mm on the door, label by hand +-0.5 mm and +-0.5 deg; design G). Recommended: a one-time calibration per printer (door closed: read the marker, close the gripper on the bar, store the marker-to-bar offset in the printer's profile; again after the gizmo is refitted). Not built. Print the label matte at the exact size (74 mm). |
| 3 | Door and handle | Unchecked | The simulated handle is design G (`models/printer/doorHandle/`), designed on the original Core One STEP and never printed or fitted; the real Core One+ (Gen 2) door and handle are not modelled (the simulation uses the original Core One meshes). The arm must never press the closed door, never lift the bar, and never touch the door after letting go; closing by guiding the bar (`unload_printer`) is simulation only. |
| 4 | Camera device config | Missing | The reBot cell reuses `configs/omts/gemini_device_config.textproto`: the upstream lab's camera serial (`device_id` `CPEB4630008M`) and a fixed exposure of 0.002 s. It needs its own config; choose exposure and gain on the real cell. Glare on the marker fails every detection (0 of 120, code 2003): print matte. |
| 5 | Driver facts | Unverified | The colour sensor's name (simulation: `rgb`; read `camera.sensor_names`); whether `distortion_params` are non-zero (if they are 0 and nothing undistorts, the error at the handle is 6.9 mm instead of 3.1); how stale a frame can be (settle the arm before capturing; 7 px of motion blur still gives 4.3 mm). |

**Accuracy.** With the marker on the handle's plate (design G) the grip point
is 0.18 m from it: the p95 error there at 0.3 px of corner noise is 3.5 mm
(`test_detect_aruco_markers`). The rest of this paragraph was measured with the
old marker on the pane, 0.36 m from the grip point (not re-run): taking only
the yaw of the marker keeps its tilt from rotating the printer position: at
the printer origin the p95 error at 0.3 px of corner noise goes from 19.5 to
6.5 mm, but at the handle's grip point it is unchanged (10.5 to 10.3 mm),
because a yaw error moves the handle 6.4 mm per degree. Synthetic images, look
pose, p95 error at the grip point (mm): ideal 2.5, sensor noise 3.1, defocus 6.7, motion blur 4.3, JPEG q60 3.1,
dark 4.1, low contrast 4.0, over-exposed x2.5 8.6, distortion not removed 6.9;
with glare on the marker it is not found. Averaging 5 frames gains only 0.2 to
0.6 mm. Sub-pixel corner refinement is already on.

**Look poses.** Solved offline for the real cell's layout (2026-12-18,
[`research/REAL_ARM.md`](../../research/REAL_ARM.md#opening-open_door_bt)), for
the sim's Orbbec and the real arm's D415 at the same joints: from the primary
pose the Orbbec is 0.27 m from the marker at 25 deg incidence (the detector
needs 10..60), 13 to 39 deg with the printer 3 cm and 3 deg off, the whole
marker in the image at every such offset, the arm 17 cm from the printer's and
door's boxes. The two fallbacks see the whole marker at the nominal pose. The
door-test layout's poses (d 0.80) were below joint2's limit once the arm model's
joint2 turned positive, and were dropped. What Gazebo showed with the earlier
poses: `research/HANDOFF.md` 5f.13.

### Door: step by step

The hinge is passive, so right after a deploy Gazebo shows the door **open**
(the SDF's joint position 0); step 3 resets Gazebo to the belief world and
closes it. Run everything from the repository root in one shell, except the GUI
(step 4), which needs its own terminal. Steps 6 and 7 run in the background of
that shell.

```bash
# 0. Once per shell
A=--address=localhost:17080

# 1. Deploy: door closed in the belief world, passive hinge, the real cell's
#    layout
bazel run //:rebot_solution -c opt --//models/printer:door=closed \
  --//models/printer:hinge=passive --//models/printer:layout=real_cell \
  --//models/printer:bed=mockup --//models/printer:collision=safe_box -- $A

# 2. Build the tools
bazel build //tools/printer:open_door_bt //tools/printer:sync_door \
  //tools/printer:control_door //research/tools:door_angle \
  //tools/world:apply_scene_updates

# 3. Reset Gazebo to the deployed layout (a deploy alone does not move it;
#    check it prints "Simulation reset successfully executed": the tool exits
#    0 even when the reset fails), then point the gz CLI at Gazebo. The
#    exports come after the deploy, which may restart the Gazebo pod.
bazel-bin/tools/world/apply_scene_updates $A --reset_sim \
  --files configs/rebot/printer_real_cell.updates.pbtxt \
          configs/rebot/real_arm/named_configurations.updates.pbtxt \
          configs/rebot/printer_door_closed.updates.pbtxt
export GZ_PARTITION=intrinsic_sim GZ_IP=10.42.0.1
export GZ_RELAY=$(kubectl get pod -n app-resources rs-gazebo-simulator-0 -o jsonpath='{.status.podIP}')

# 4. Gazebo GUI, in its own terminal (with the GZ_* exports of step 3), after
#    the reset: a GUI open during the reset mis-draws the scene, so close any
#    open Gazebo GUI first
gz sim -g

# 5. (Optional) look at the tree without running it
bazel-bin/tools/printer/open_door_bt $A --no_run

# 6. Record Gazebo's poses (background; stop it in step 8)
gz topic -e -t /world/default/pose/info --json-output > /tmp/poses.jsonl &
REC=$!

# 7. Keep the belief door in step with Gazebo for a live RViz (background)
bazel-bin/tools/printer/sync_door $A > /tmp/sync.log 2>&1 &
SYNC=$!

# 8. Run the behavior: look, find the printer, grab the bar, open the door,
#    release and retreat (--dump=/tmp/door.textproto saves the tree instead).
#    It refuses (exit 4) unless the belief and Gazebo doors are closed.
bazel-bin/tools/printer/open_door_bt $A --target_deg=90

# 9. Stop the background jobs and read the result
sleep 3; kill $SYNC $REC
bazel-bin/research/tools/door_angle /tmp/poses.jsonl --every 100000
bazel-bin/tools/printer/control_door $A   # status: belief door_hinge, in deg
```

To run it again, close the door first, in the belief world and in Gazebo:
repeat steps 3 and 4 (or run `demo_open_door.sh`, which does all of it).

If a run stops with "Conductor failed to prepare for process start", the
executive was busy or restarting: run it again. If it stops with "Cannot delete
process behavior tree ... RUNNING", an earlier run is still executing; wait for
it. If the marker is not found the tree fails at the detection step with the
skill's error.

## Explore and unload (simulation only): `unload_printer`

`//tools/printer:unload_printer` finds the printer, opens its door, takes the
part off the bed to the outfeed and closes the door, with the wrist D415, in
simulation only (it refuses a real cell). Its parameters are in
`configs/rebot/app_config_unload.yaml`; **while that file's
`unload.placeholders` list is not empty, the tool refuses to run (exit 3)**.
It is empty now: the poses and angles come from the offline geometry study
(scan poses, bed views A and B, handle looks, outfeed line, release at 6 deg),
since run in Gazebo (results below).

**The real arm: `--real_arm`.** The flow's decisions come from the belief
world; Gazebo only measures what the real cell does not: the door angle and
where the part is. With `--real_arm` nothing is measured and the door is
assumed:

| Where | Simulation (default) | `--real_arm` |
|---|---|---|
| Before the run | Gazebo's door shut, Gazebo and belief agree | the belief's door (shut); a person checks the real door and gripper |
| After opening | Gazebo's door, written to the belief | the angle the swing reached (the door tree writes it) |
| The part | compared with Gazebo's; rise, hold and place checked | the camera's pose only; rise, hold and place not checked |
| Before closing | the camera's handle angle must agree with Gazebo's | the camera's handle angle is the door's (bar and handle must agree) |
| After the closing arc | Gazebo's door (a corrective step above 10 deg) | the release angle (`unload.close_release_deg`) |
| After letting go | Gazebo's door at most 1 deg | shut (the self-closing hinge), assumed |

It is required on a real deployment (without it the tool refuses one) and
works in simulation too, to rehearse that run: the arm moves in Gazebo, but
the flow does not read it. `--test_door_drift_deg` is refused with it. What
has run: the flow's unit tests in this mode, and one rehearsal in simulation
(exit 0; afterwards Gazebo showed the door shut and the cube 5.5 mm from its
outfeed spot, research/HANDOFF.md 5i). Nothing ran on the real arm. The real arm needs the reBot's ICON hardware
module in the deployment and the real D415 perception (`locate_known_part` and
`locate_door_handle` on real depth images, research/HANDOFF.md 5f.11). The
first real run is planned only with a part the perception is set up for (one
of `unload.parts`, e.g. the 40 mm cube), not with arbitrary prints.

```bash
bazel run //tools/printer:unload_printer -- --address=<cluster>:17080 \
  --real_arm --printer=printer_<name> --wait_ready_min=60
```

**Printer status before the door opens.** Right after the marker scan (the
printer is then only added to the belief world; the arm stays outside, at
the last scan pose, door shut), the flow asks the printer's PrusaLink service
instance for the status. The instance is `--printer`, else `prusalink`, else
the registered printer (`setup_printer`) whose marker id is the door's: the
credentials are not read at run time, they were saved by `setup_printer` and
built into that instance's config when the solution was built, and the
service holds them. If the print is finished but the bed is too high, the
bed is lowered (once). If the printer is still printing, cooling or lowering
the bed, the flow waits, reading every 15 s, for up to `--wait_ready_min`
(60 by default; 0 stops at once); a blocked printer, an unknown or changed
job, or three unanswered reads in a row stop it (exit 13) with the door
shut. Only `ready_for_unload` from the service lets the door open.

```bash
# The door must start closed: --//models/printer:door defaults to open, and
# the restore refuses a door that is not shut (exit 10).
bazel run //:rebot_solution -c opt --//:camera=realsense \
  --//models/printer:layout=unload --//models/printer:door=closed \
  --//models/printer:hinge=self_closing -- --address=localhost:17080
# The gz CLI's environment, as for sync_door (demo_open_door.sh):
export GZ_PARTITION=intrinsic_sim GZ_IP=10.42.0.1
export GZ_RELAY=$(kubectl get pod -n app-resources rs-gazebo-simulator-0 -o jsonpath='{.status.podIP}')
bazel run //tools/printer:unload_printer -- --address=localhost:17080 \
  [--outfeed_spot=K] [--printer=<instance>] [--skip_status] [--skip_close] \
  [--stop_after=<step>] [--test_door_drift_deg=<deg>]
```

Unlike the cycle (one tree), it runs one operation per step and checks each
result on the host before the next step (docs/ARCHITECTURE.md, invariant 1's
exception). Each check prints one line: what was measured, against which
limit. The limits are in `tools/printer/unload_flow.py`.

| Step | Operation | Checked before going on | Exit |
| :--- | :--- | :--- | :--- |
| restore | Reset belief and Gazebo to the initial world, open the gripper | arm within 0.06 rad of `unload.start_joints` (the real arm rests 0.05 off the simulated park on joints 2 and 3), nothing held, Gazebo's door at most 2 deg, printer on `rebot_ground`, Gazebo where the belief is (15 mm), outfeed spot free of any object standing in the world (100 mm); then the printer and the parts are deleted from the belief world only | 10 |
| scan | JOINT moves through `unload.scan_joints`; at each, settle and detect the marker. A failed move stops the tree; only a failed detection goes to the next pose | printer x -30..+10 mm, y and z within 30 and 10 mm of nominal, yaw 3 deg, tilt 3 deg | 11 |
| spawn_printer | `create_object` at the measured pose, door closed, bar at rest, `view` and `outfeed_transit` written | exactly one object added, read back within 1 mm and 0.1 deg, door 0.5 deg, bar 0.02 rad; else it is deleted again | 12 |
| status | `read_printer_status` on `--printer`, else the `prusalink` instance, else the registered printer (setup_printer) whose marker id is the door's (`--skip_status` skips it; needed in simulation unless that printer or the mock printer answers); with an unload bed height, `lower_printer_bed` first when a known finished job's bed is not that low, then a second read; a printer printing, cooling or lowering its bed is waited for (every 15 s, `--wait_ready_min`, default 60) with the door shut | connected and ready for unload | 13 |
| open_door | The door tree without the marker step, to the door's 90 deg stop (no fallback; the grip's turn capped at `door.end_angle_to_radius_deg` -140, so the 60 mm back-off keeps the wrist off joint 1's axis) | Gazebo's door at rest (two readings 1 s apart in simulation time, within 0.5 deg) in 88..90 deg; on `--real_arm` assumed at 90 | 14 |
| look | Move to `view` (bed view A), settle, `ai.omts.locate_known_part` (gripper rows from 480 ignored); if not located, the same from bed view B (joints) | score, margin, coverage, upright (5 deg), on the bed, standing on it, where the arm can take it (lateral +-30 mm, depth -30..+90 mm from the bed's centre, the grasp heading within 8 deg of 4 deg per cm of lateral offset), within 10 mm and 5 deg of Gazebo's part | 15 |
| spawn_part | `create_object` as `unload_part` | as spawn_printer | 16 |
| pick | Outfeed spot frames for this part's height, `plan_cuboid_grasp` (the pose in root), approach, close, attach, lift 20 mm straight up (world z), then 200 mm level along the printer's +y, both LINEAR with the tool's orientation kept (not along the tool's axis and not back to the pre-grasp: with the D415 both hit the printer's mid rail) | rose at least 10 mm in Gazebo and within 20 mm of where the gripper has it; else detached in the belief | 17 |
| place | The outfeed release | still held before; within 15 mm of the spot and 5 mm of its rest height after | 18 |
| find_handle | With `unload.handle_look_joints` (none in the committed config: no pose within the real arm's limits sees the bar at the 90 deg stop): JOINT moves through them, `ai.omts.locate_door_handle` over 75..90 deg; without: the door where the opening left it (Gazebo, or assumed on `--real_arm`) and the bar from the door model | 75..90 deg; with a look also the bar on its circle (15 mm) and the skill's and the bar's angles within 2 deg of Gazebo's | 19, 23 |
| guide_door | Approach (open the gripper; with the belief door set closed, write the opening's own arc from the closed door to the measured angle, same origin and capped grip turn, for up to three waypoint layouts, steps of at most 2.5 deg, those whose waypoint nearest `close_release_deg` is within 0.25 deg first (`door.reverse_layouts`); put the belief door back; move to the arc's retreat, where the opening's back-off ended); plan each layout in turn (a separate `preplan_motion` operation each, nothing moves) as exactly the two `move_robot` calls that then run, the LINEAR grasp of the arc's last waypoint and the blended JOINT swing back through its waypoints to the release waypoint; a layout that fails to plan (FAILED) hands over to the next, while a plan that was cancelled, suspended or lost stops the run and the arm stays where it is; once one plans, the door is measured again (at rest, within 0.5 deg of the angle the arcs were made for); only then: grasp, close, one JOINT swing. If nothing plans, the door moved, or the approach fails, the arm never touched the door: no back-off, it goes back by the handle looks and parks (the straight joint move, else one planned around the door), and says "close it by hand" and where the arm is, from its joints: parked, at the handle look (no park could be planned; clear of the door at 90..180 deg), or neither (check it) | the door at rest while held; above 10 deg one corrective step | 20 (also when that park fails) |
| release_door | Always once guide_door's grasp started (also after its failure or Ctrl-C), and it runs to its end (further Ctrl-C or SIGTERM wait for it): open, dwell, belief door, back off 60 mm, park at the start (if Gazebo cannot be read: no park, the arm stays after the back-off, and the run stops; if no park can be planned, as after a swing interrupted at about 68 deg, the arm stays backed off with the fingers open, it says so from the arm's joints, and the run stops: 21, or the guide's own code) | closed is Gazebo's door at most 1 deg, else "left at X deg" | 21, 22 |

Before every operation from open_door on, and after each one also when it
failed, Gazebo's door and bar angles are written to the belief world. Gazebo
must be readable throughout; the tool never takes the belief in place of a
measurement. Ctrl-C or SIGTERM cancels the running operation (a suspended one
is cancelled too, so nothing resumes it past the checks) and exits 130, also when it arrives during a
Gazebo read between operations (no further operation starts); from
the opening's start, and from the grasp of guide_door on, it still lets go of
the handle first, and a further Ctrl-C or SIGTERM during that release is only
noted ("the arm lets go of the handle first"): the release runs to its end and
the run then exits 130 (before the grasp nothing is held: the arm stays). The
messages of the trees' own Fail nodes (for instance the opening's "No door
swing could be planned") are printed with the failure. There is no resume: a run
starts again at the restore. Exit 0 done, 2 bad flags, 3 placeholders, 4
refused (not simulated, executive busy), 6 setup failed, 22 door left open, 23
door out of the arm's reach for closing.

Simulation results (2026-12-17/18, `research/HANDOFF.md` 5i, on the former
180 deg hinge and the old joint limits): cube, Benchy and 80x20x40 block taken
to the outfeed and the door closed by itself after release at about 6 deg.
Since the merge with the real-arm door work (2026-12-23) the door stops at
90 deg and the arm has the real limits. The closing then guides the door back
along the opening's own arc in reverse and lets go on its waypoint nearest
6 deg (2026-12-23, `research/HANDOFF.md` 5i): in Gazebo the whole unload ran
(door opened to 89.4 deg, cube 5.8 mm from spot 0, let go at 6.1 deg, door
shut by the hinge), and so did the `--real_arm` rehearsal in simulation.
The closing guide's contact forces cannot be judged in
simulation, and the camera's handle angle is only a check: the belief door is
set from Gazebo's angle, not from the camera.

### Running it repeatedly (simulation)

* **Printer status.** The status step asks `--printer`, else the `prusalink`
  instance, else the registered printer (setup_printer) whose marker id is the
  door's. When that printer does not answer (exit 13, `DEADLINE_EXCEEDED`),
  run with `--skip_status`. When the service has an unload bed height
  (`--//:printer_unload_bed_z_mm`) and the bed of the finished print is not
  that low, the step first runs `lower_printer_bed` (only for a known job),
  then reads the status again; a failed move is exit 13 too, with the door
  still shut. `--skip_status` skips the lowering as well. To try the
  lowering alone, without a print: the working check in
  [`services/prusalink/README.md`](../../services/prusalink/README.md#working-check-lowering-the-bed-without-waiting-for-a-print).
* **Changing the parts or the printer's pose.** A run leaves the belief world
  as it explored it (printer spawned at the measured pose, the parts deleted,
  `unload_part` at the outfeed). Bring back the initial world first by
  deploying again (the deploy command above, about 50 s), then apply the change
  to both the active and the initial world, or the next run's restore undoes
  it:

  ```bash
  bazel run //tools/world:apply_scene_updates -- --address=localhost:17080 \
    --files /abs/path/my_layout.updates.pbtxt --update_init_world --reset_sim
  ```

  Applied right after a run instead, it skips every rule ("no update rules
  apply to objects in the active world"), and a bare `--reset_sim` rebuilds
  Gazebo from the explored belief (printer at the scanned pose, parts gone).
* **Gazebo's memory.** The simulator grows by about 0.5 GB per run and is
  killed at 12 GiB (the next run then fails at the scan, "Couldn't find camera").
  Restart it about every 15 runs, then export its new address:

  ```bash
  kubectl delete pod -n app-resources rs-gazebo-simulator-0
  kubectl wait -n app-resources --for=condition=Ready pod/rs-gazebo-simulator-0 --timeout=180s
  export GZ_RELAY=$(kubectl get pod -n app-resources rs-gazebo-simulator-0 -o jsonpath='{.status.podIP}')
  ```
* **Door drift (test aid).** `--test_door_drift_deg=X` (simulation only, (0,
  90]) sets the door to X deg just before the handle search: the belief door
  is set and Gazebo is reset from the belief world, as a real door may drift
  after it was opened. That reset also rebuilds the other objects from the
  belief (the placed part becomes `unload_part` in Gazebo). Below 75 deg the
  run stops (exit 19) without touching the door. Refused (exit 2) with
  `--skip_close` or a `--stop_after` before find_handle, where it could not
  act.

## The flow

```
 you (curl, or any sender of G-code)
   │ PUT file, Print-After-Upload                                      A: separate
   ▼                                                                      machine
 PRINTER  (tools/mock_printer, or a real PrusaLink printer)
   ▲   GET /api/v1/status, /api/v1/job, then the file at refs.download
   │
 PRUSALINK SERVICE   in the reBot solution, polls every 2 s               B: Intrinsic
   new job? ─► download ─► check it is G-code ─► gcode_to_stl ─► compound.stl
   ▲          (job_id, name, size, file time seen before? skip)
   │ gRPC
 SKILLS  read_job_model / wait_for_job_model        "the model exists, start the next process"
         read_printer_status / wait_for_printer_ready  "finished and cool, unload"
```

Details of the service (routes, storage, resends, failures):
[`services/prusalink/README.md`](../../services/prusalink/README.md).

## Step by step

Everything starts in `/home/berti/gits/intrinsic-omts` (one terminal each;
five if you want every view). A cluster must be running at `localhost:17080`.

**Terminal 1: the mock printer** (the disposable one; any machine; leave it open).
It shows a live screen and needs nothing else:

```bash
python3 tools/mock_printer/mock_printer.py
```

**Terminal 2: deploy the reBot solution with the printer service** (once;
replaces the active solution; the command exits and the cluster keeps running):

```bash
bazel run //:rebot_solution -c opt -- --address=localhost:17080 --operation_mode=sim
```

With no printer arguments the service looks for the mock and says so. For a
real printer add `--//:printer_url=http://<ip> --//:printer_username=<user>
--//:printer_password=<password>` before the `--`. Check the route taken:

```bash
curl -sS http://localhost:17080/ext/services/prusalink/healthz
# {"route": "mock", "printer_url": "http://10.42.0.1:18081", "storage_dir": ..., ...}
# route "configured": the printer you passed. printer_url null: not found yet.
inctl service state list --address localhost:17080     # prusalink: Enabled
```

(From inside the cluster the host is the default gateway, `10.42.0.1` on k3s;
the mock listens on all interfaces.)

**Terminal 3: the skills, live** (both read skills, one real Executive call
each per refresh; the first run builds the tool):

```bash
bazel run //tools/printer:printer_skills -- --address=localhost:17080 --mode=monitor
```

**Terminal 4: send the job.** Any G-code or bgcode works; the
original file stays where it is and is only read. This one is a test fixture:

```bash
F=tests/unit/testdata/prusaslicer_2_9_7_part.bgcode   # from the repo root
curl --digest -u maker:mock-only -sS -w "HTTP %{http_code}\n" -X PUT \
  -H 'Print-After-Upload: ?1' -H 'Overwrite: ?1' -T "$F" \
  http://localhost:18081/api/v1/files/local/part.bgcode
```

Expect `HTTP 201`. What you see, within a few seconds:

1. Terminal 1: `PRINTING`, job 1, the progress bar moving for 7 s, then
   `FINISHED`, the bed cooling from 60 to 24 °C over 7 s.
2. Terminal 3, `read_job_model`: `DOWNLOADING`, `CONVERTING` (about 5 s), then
   `MODEL_READY` with the STL path (`MODEL_READY` is the signal for the next
   process to start). `read_printer_status`: `WAITING_FOR_PRINT` while it
   prints, `WAITING_FOR_COOLING` after `FINISHED` above the unload temperature (30 °C
   unless the service is configured otherwise), and `READY_TO_UNLOAD` once it
   is below it (the signal to unload).

**Where the model is.** In the service's container,
`/tmp/prusalink/jobs/1_warrior.bgcode/compound.stl`, and served to you:

```bash
curl -sS -o /tmp/warrior.stl http://localhost:17080/ext/services/prusalink/v1/jobs/1/model.stl
curl -sS http://localhost:17080/ext/services/prusalink/v1/jobs | python3 -m json.tool
```

**Sending the same model again** (once the first job is `FINISHED`; the mock
answers 409 while a job runs, as PrusaLink does): repeat the Terminal 4 `curl`.
It is job 2, a new folder, and `reused: true`: the conversion is copied, not
redone. **A file that is not G-code:** `printf 'hello\n' > /tmp/notes.gcode`
and upload it as `notes.gcode`: `MODEL_FAILED` with the reason.

**Waiting skills** (what a process chain uses; Terminal 5, before sending a
job, for a model, then for the unload signal):

```bash
bazel run //tools/printer:printer_skills -- --address=localhost:17080 \
  --mode=wait-model --after-job-id=0 --timeout=120   # returns READY when the STL exists
bazel run //tools/printer:printer_skills -- --address=localhost:17080 \
  --mode=wait --job-id=1 --timeout=180               # returns READY when finished and cool
```

Other modes: `--mode=read`, `--mode=model` (one snapshot), `--mode=watch`
(repeats), `--mode=lower-bed` (needs the service's unload height, or
`--target-z`; moves the printer's bed). `--job-id` limits a skill to one job; without it any job is accepted.
`--after-job-id` ignores jobs up to that id.

**Without the mock's automatic timing:** `--print-seconds=0` on the mock; then
`f` finishes, `c` cools the bed, `i` sets idle (keys on its screen).

**Solution state**, if you want it (the skills already show what matters):

```bash
inctl service state list --address localhost:17080
curl -sS http://localhost:17080/ext/services/prusalink/healthz
curl -sS http://localhost:17080/ext/services/prusalink/v1/status
```

**Stop:** `q` in the mock, `Ctrl-C` in the monitor. The cluster and service keep
running; the stored models stay until the container restarts.

**Without the cluster** (the service as a plain process):
`bazel run //services/prusalink:prusalink_server` (it finds the mock on
`127.0.0.1`), then `curl http://127.0.0.1:18080/v1/model`.

## `gcode_to_stl`

```bash
python3 tools/printer/gcode_to_stl.py job.bgcode --out job_toolpaths
```

Every extruded move becomes a box (length x `;WIDTH:` x `;HEIGHT:`), grouped
by `;TYPE:`. Coordinates are the printer's bed frame (mm).

### What it writes: the model and its supports

| File | Contents | Use |
| --- | --- | --- |
| `compound.stl` | every type except `--exclude` (default `Custom`, the purge line): part **and** supports **and** brim | what is physically on the bed |
| `part.stl` | the designed object only: no supports, brim/skirt, wipe tower or purge | the shape to train a pose model on |
| `supports.stl` | `Support material` + `Support material interface` only | where supports are, e.g. to know what to break away |
| `by_type/<type>.stl` | one file per `;TYPE:` (`perimeter`, `external_perimeter`, `solid_infill`, `support_material`, ...) | inspect or combine types yourself |
| `summary.json` | per type: segments, triangles, volume, bounds, `included`; plus `part`, `supports` and `compound` totals, layers, warnings | check what a job contained |

`part.stl` and `supports.stl` exist only when the job has such extrusions
(a print without supports has no `supports.stl`). Supports come from the
slicer's own `;TYPE:` label, so nothing is guessed: a support is whatever the
slicer printed as support. The two files add up with the brim/skirt to
`compound.stl`.

Through the service the same files are served per job:
`/v1/jobs/<id>/model.stl` (= `compound.stl`), `part.stl`, `supports.stl` and
`by_type/<type>.stl`; on disk they are in
`<storage>/jobs/<id>_<name>/`.

* Reads ASCII and binary G-code (libbgcode v1; heatshrink and MeatPack are
  decoded in pure Python). Standard library only.
* Follows G2/G3 arcs (the Core One profile emits thousands), absolute and
  relative extrusion, and MeatPack lines with the spaces removed. Skips the
  `;MOVING_UNRETRACT_START/END` moves PrusaSlicer 3.x adds around wipe-tower
  de-retraction.
* It is an envelope of the plastic at toolpath resolution, not the designer's
  mesh: layer-stepped, detail below the nozzle width is lost, boxes of
  neighbouring paths overlap (no boolean union), and the file is large (33 MB
  for a 25k-triangle model). It has no model frame, so the pose against the
  source STL cannot come from G-code alone.
* **One compound for the whole job.** Objects are not separated; see
  "Limits" below.

Checked on a Core One L G-code job (not the project printer): binary and
ASCII exports give identical toolpaths, and the model's solid types add up to
within 1% of the STL's volume.

## Limits

* **Several objects on the bed:** all are in one `compound.stl` / `part.stl`,
  with their supports in `supports.stl`. Nothing separates them yet. If the slicer labelled objects
  (`; printing object <name> id:N copy M` for OctoPrint style, `M486` for
  firmware style) the G-code says which extrusion belongs to which; the
  tools do not use it yet.
* **One exported model that is really several bodies:** the slicer treats it
  as one object, so there is no label to split on. Separating the pieces
  would need clustering of the toolpaths by connectivity; not built.
* Brim, skirt and purge lines are in the G-code (and in `by_type/`), but the
  purge line is excluded from the compound by default.

## After a reboot

The cluster (k3s) and Docker start by themselves and the deployed solution
comes back (about 5 minutes; wait until `kubectl get pods -A` shows no
`0/1`). Jobs the service had converted are lost (its storage is in the pod).
The mock and the monitor are not services: start them again.

| Terminal | Folder | Command |
| --- | --- | --- |
| 1 | `~/gits/intrinsic-omts` | `python3 tools/mock_printer/mock_printer.py` (leave open, live screen) |
| 2 | `~/gits/intrinsic-omts` | `bazel run //tools/printer:printer_skills -- --address=localhost:17080 --mode=monitor` |

Checks, in order: `kubectl get pods -A | grep -v Running` shows nothing
(except the header); `curl -s localhost:17080/ext/services/prusalink/healthz`
answers `"route": "mock"` and a `printer_url` once terminal 1 is up (a few
seconds); the monitor shows `IDLE`, `NO_JOB`. Then send a job (the curl
step above); terminal 1 shows the upload and `PRINTING`, the monitor goes `WAITING_FOR_PRINT` -> `READY_TO_UNLOAD` and `MODEL_READY`.

Redeploy only if the cluster was reset or the code changed:
`bazel run //:rebot_solution -c opt -- --address=localhost:17080`.
If a skill call hangs with no output, the Executive is stuck (it spins at
~1 CPU and logs nothing): `kubectl rollout restart deploy/executive -n
app-intrinsic-app-chart`.
