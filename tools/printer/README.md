# From the printer's G-code to a model, and the skills that report it (`tools/printer/`)

Goal: while a print runs, know what it deposits (shape, supports, bed
position), to train a pose model for the finished part. The printer is the only
part guaranteed to be in the system, so everything starts from what the printer
receives. Plan and status: `research/PRINTER_SERVICE_HANDOFF.md`.

| Tool | Target | What it does |
| :--- | :--- | :--- |
| `mock_printer` | `python3 tools/mock_printer/mock_printer.py` | A disposable fake PrusaLink printer with a live screen. [README](../mock_printer/README.md). |
| `gcode_to_stl.py` | `//tools/printer:gcode_to_stl` | G-code or bgcode to a compound STL. The PrusaLink service runs it on every new job; also usable by hand. |
| `printer_skills` | `//tools/printer:printer_skills` | Runs the four printer skills through the Executive (no robot motion); `--mode=monitor` is a live screen of both read skills. |
| `setup_printer` | `//tools/printer:setup_printer` | Registers a printer: asks for its address and PrusaLink login (password not echoed), checks it, saves a profile (`~/.config/omts/printers/<name>.json`, mode 0600), gives it its own door marker id and writes the marker as an exact-size PDF with a 100 mm scale bar: 74 mm by default, the size the door handle's 100 mm marker plate holds (design G; the label with its white quiet zone is 99.2 mm, cut on its outer edge and stuck aligned to the plate's edges: the plate is the template). `list`, `remove`, `measure` (only a calipers check of the printed black square, 74.0 +- 0.3 mm). The solution reads the folder when it is built and adds one service instance per printer. Only the mock printer has been tried. |
| `watch_printers_bt` | `//tools/printer:watch_printers_bt` | Reads every registered printer's status (one `read_printer_status` call each) and, for the first connected, finished, cool one with a new job, finds that printer's own marker and opens the door (simulation only). `--report`, `--stop`. |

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

## Door (simulation only)

Real-printer behavior is unverified. Make sure the door is closed when
starting: the tree plans from the closed door. To run everything directly:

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
motion. **Pull only, no lift:** the arm never pushes the bar towards the
printer, never lifts it, never brushes the marker plate and never closes the
door (on the real door a push loads the pane's edge and the stock handle's
flange, and a lift slides the printed rail up off the strip; the simulation
cannot show that). Results in simulation: `research/HANDOFF.md` 5f.13 (with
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
door's 90 deg stop, with a 60 deg fallback (`research/REAL_ARM_DOOR.md`); the
door-test layout (d 0.80) has no look poses any more.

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
| Swing | A chain of Branches, longest first (90, 60 deg in `configs/rebot/app_config.yaml`): `ai.intrinsic.preplan_motion` plans the swing (moves nothing); if the preplan passes (a close proxy for `move_robot`'s own plan; any preplan error counts as "cannot be planned"), `move_robot` (blended JOINT through the arc frames), then `update_world` sets the belief door joint (best effort); if that `move_robot` fails, release, back off and fail; if the preplan fails, try the next shorter one; none plans: release, back off and fail |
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
| 3 | Door and handle | Unchecked | The simulated handle is design G (`models/printer/doorHandle/`), designed on the original Core One STEP and never printed or fitted; the real Core One+ (Gen 2) door and handle are not modelled (the simulation uses the original Core One meshes). The arm must only pull the bar (never push it towards the printer, never lift it). |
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
`research/REAL_ARM_DOOR.md` 8b), for the sim's Orbbec and the real arm's D415
at the same joints: from the primary pose the Orbbec is 0.27 m from the marker
at 25 deg incidence (the detector needs 10..60), 13 to 39 deg with the printer
3 cm and 3 deg off, the whole marker in the image at every such offset, the arm
17 cm from the printer's and door's boxes. The two fallbacks see the whole
marker at the nominal pose. The door-test layout's poses (d 0.80) were below
joint2's limit once the arm model's joint2 turned positive, and were dropped.
What Gazebo showed with the earlier poses: `research/HANDOFF.md` 5f.13.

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
(repeats). `--job-id` limits a skill to one job; without it any job is accepted.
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
