# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

This repository adapts OMTS (Open Machine Tending Solution), a reference machine-tending app built on Intrinsic Core and its Solution Building Library (SBL) Python SDK, to 3D printer tending. Upstream's default cell tends a CNC machine; here the `omts` cell has a 3D printer where the CNC stood, and the main cell is the reBot (`//:rebot_solution`, run with `omts_app` and `configs/rebot/app_config.yaml`). Everything builds with Bazel (Bzlmod; `@intrinsic-core` and `@intrinsic_apis` are fetched from the same GitHub archive of a pinned intrinsic-core commit via `archive_override` in `MODULE.bazel`, pinned by `INTRINSIC_CORE_COMMIT` + `INTRINSIC_CORE_SHA256`, not by a release tag; `@intrinsic-core` also applies the patches in `bazel/patches/`). Meshes (`*.glb`) are plain files in git; the repository no longer uses Git LFS (#173).

## Current direction

The `research` branch is adapting OMTS into a 3D-printer-tending solution with a low-cost Seeed reBot Arm. ICON support for the arm is expected from Intrinsic Core, and the hardware target is an NVIDIA Jetson (ARM64). The project is tested with the Prusa Core One+ (Gen 2); work is in simulation, with a printer model built from the original Core One meshes, so real-printer behavior is unverified. How to run the reBot cell: `research/REBOT_OMTS_APP.md`. Plan, decisions and open questions: `research/HANDOFF.md` (milestone plan in §5). Printer-side design (plate-layout localization, grasp planning, camera checks): `research/PRINTER_UNLOADING.md`. The `feat/printer-door` line adds door opening in simulation (marker id 1 on the door handle's marker plate, 74 mm, seen from a look pose with fallback look poses solved for the real cell's layout, a printable door handle (design G, `models/printer/doorHandle/`: one print, a rail on the stock handle, straight arms, a turning bar and the marker plate; blue-green meshes, box collisions; the arm pulls the bar to open and never lifts it; it pushes the bar only along a closing arc and lets go before the door is shut: the real arm's `tools/printer/close_door_bt` (`research/REAL_ARM.md` section 4, release at 20 deg for the magnet) and, in simulation, `unload_printer` (release at about 6 deg for the self-closing hinge)), a skills-only behavior tree (`ai.omts.detect_aruco_markers`, `ai.omts.generate_arc_frames` plus core skills; `tools/printer/open_door_bt`) whose swings are the branches of one Selector, each run only if `ai.intrinsic.preplan_motion` plans it, opening the door to its 90 deg stop (the hinge's limit since the real door was measured, its pin moved to the measured place, joint q = pi/2 - angle; `research/REAL_ARM.md` section 3) with a 60 deg fallback, `tools/printer/demo_open_door.sh` in the real cell's layout (`--//models/printer:layout=real_cell`, the printer anchored to `rebot_ground` where the real one stands); `research/HANDOFF.md` 5f, current state in 5f.9, open items in 5f.10, real-camera readiness (not ready for a real grasp) in 5f.11); `//:perception_check_solution` (a camera, the NVIDIA pose estimator and known parts, no arm; `--//:camera=orbbec|realsense`, and `--//:realsense_driver` for the D415's driver as a cluster service, `services/realsense_driver/`, `research/HANDOFF.md` 5h) and `--//models/printer:layout=cube40` (the reBot cell with a real 40 mm cube measured by the D415, `configs/rebot/app_config_cube40.yaml`) are opt-in and change nothing else, except two guards in unflagged tools: `research/tools/configure_cell --apply` and `fill_outfeed` check the live printer's position first (they warn when it is not where the distance puts it, and refuse, unless `--accept_printer_move`, when it is in another layout), and `tools/world/apply_scene_updates` warns about layout and door files that override each other, while its `--setup` discovery skips the layout files and the closed-door state (it still applies `test_parts.updates.pbtxt`, whose rules for objects not deployed are skipped); printers are registered with `tools/printer/setup_printer` (one PrusaLink service instance each, read from a folder when the solution is built) and `tools/printer/watch_printers_bt` loops over them (`research/HANDOFF.md` 5f.12); a real Core One was read once (it stops listing a job once FINISHED, so the service remembers the last print it saw), and `--//:printer_unload_bed_z_mm` makes a finished print ready only with the bed that low, lowered by `ai.omts.lower_printer_bed` (a one-move job, never homing; `research/PRINTER_SERVICE_HANDOFF.md` §4); other real-printer behavior is unverified. `//tools/printer:unload_printer` (`research/HANDOFF.md` 5i, `tools/printer/README.md`) runs the whole unload from a blank belief world in simulation (the goal is the real reBot: `--real_arm` assumes the world from the belief instead of reading Gazebo, the door where each step leaves it and the camera's handle angle before closing; still needed are the reBot ICON hardware module and the real D415 perception; the first real run is planned only with a part the perception knows): marker scan from fixed poses, printer spawned where found, the printer service read (waiting, door shut, while it prints or cools; `--wait_ready_min`), door opened to its 90 deg stop (the grip's turn capped, `door.end_angle_to_radius_deg`, so the back-off clears joint 1's axis), part identified with the CPU skill `ai.omts.locate_known_part`, picked, lifted 20 mm, placed on the outfeed, door guided back from where the opening left it (75-90 deg, read from Gazebo or assumed; no handle look: none within the real arm's limits sees the bar at the stop) along the opening's own arc in reverse (written again from the closed door to that angle, about 2 deg steps) and released on the waypoint nearest 6 deg for the self-closing hinge; it needs `--//:camera=realsense --//models/printer:layout=unload --//models/printer:door=closed --//models/printer:hinge=self_closing`, which now also put the D415 on the reBot's wrist. The arm may guide the door closed by the bar but never presses it shut, lifts the bar or touches the door after letting go. The real B601-RS is driven behind `--//:rebot_hardware=real` (`research/REAL_ARM.md`, `research/HANDOFF.md` 5g; its ICON hardware module, `hardware_modules/actuator_chain`, needs the private actuator_chain library checked out at `../actuator_chain` and `--config=rebot_real`, which overrides the module with it; otherwise the module resolves to an in-repo stub, `third_party/actuator_chain_stub`, so everything else analyses and builds and only that module's build fails); the reBot model follows the real arm's joint signs and limits in every cell, simulation included.

## Workflow

Development is a spiral: start with the simplest thing that works and add one layer of complexity per step, with something to demo at the end of every step.

- Plan work as a sequence of small steps, each ending in a concrete demo (what is deployed, what is shown). Milestones are split this way in `research/HANDOFF.md`.
- Keep the existing cells (`omts`, `lab_bb_01`) building and working. Add new behavior alongside, behind config or the `//:setup` flag, rather than replacing it.
- Prefer the smallest change that makes the next demo possible. Defer generality (other printers, perception, hardware) until a step needs it, and note it as later work instead of building it early.
- After each step, update `research/HANDOFF.md`: mark the step done, record what was learned, and re-plan the next steps if it changed them.

## Commands

```bash
# Unit tests (hermetic, no cluster/hardware needed)
bazel test //tests/...
bazel test --test_output=errors //tests/unit:test_behaviors   # single target

# Lint / format (mirrors CI: buildifier + ruff)
./tools/lint.sh
./tools/format.sh

# Deploy the solution (default cell is omts; lab cell via flag)
bazel run //:omts_solution -c opt -- --address=localhost:17080
bazel run //:omts_solution -c opt --//:setup=lab_bb_01 -- --address=localhost:17080

# Deploy the reBot printer-tending cell (sim by default). With the pose
# estimator's models (needs a local SAM 3 export; research/REBOT_OMTS_APP.md):
bazel run //:rebot_solution -c opt -- --address=localhost:17080
bazel run //:rebot_solution -c opt --//:perception_models \
  --repo_env=NVIDIA_POSE_ESTIMATOR_MODELS_DIR=$HOME/intrinsic-models/nvidia_pose_estimator \
  -- --address=localhost:17080

# Camera-only perception check with the RealSense D415 (no arm; the driver
# bundle is a local build, services/realsense_driver/README.md):
bazel run //:perception_check_solution -c opt --//:camera=realsense \
  --//:realsense_driver \
  --repo_env=REALSENSE_DRIVER_BUNDLE=<absolute path of realsense_driver.bundle.tar> \
  -- --address=localhost:17080

# Set the reBot cell's printer distance, camera offset and target at run time
# (research/REBOT_OMTS_APP.md; values in configs/rebot/cell_params.yaml)
bazel run //research/tools:configure_cell -- --out /tmp/cell

# Push configs/<cell>/*.updates.pbtxt to the live world (--reset_sim also syncs Gazebo)
bazel run //tools/world:apply_scene_updates -- --address=localhost:17080 --reset_sim

# Run the machine-tending app against a running deployment
bazel run //src:omts_app -- --address=localhost:17080 --config=configs/omts/app_config.yaml \
  [--num_cycles=N] [--simulation_mode=fast_preview] [--reset_sim]
```

The pose estimator must be registered before `omts_app` can do vision-guided picks (`//tools/pose_estimation:register_using_train_service`, see README §5.3). The reBot cell registers it itself: its config has a `vision.registration` section, which makes the tree call the `ai.omts.register_pose_estimator` skill (`skills/perception/`) once, before the cycles and before the arm moves. Other operational tools (jogging, gripper, machine I/O, calibration, `inspect_world`) are listed in `tools/README.md`.

CI runs `bazel build --nobuild //...` (analysis only, since full compile does not fit on a GitHub runner) plus `bazel test //tests/...`. Analysis catches stale `@intrinsic-core` labels and missing deps, so run it locally after changing BUILD files or bumping Intrinsic Core.

## Style

- Python 3.11, ruff with **2-space indentation**, line length 80, double quotes (`pyproject.toml`). First-party imports are absolute from the repo root: `from src.core.config import ...`.
- Every new Python module needs a `py_library`/`py_test`/`py_binary` in its package's `BUILD` (using `@intrinsic-core//bazel:python.bzl` macros); tests are `absltest`-based and declared individually in `tests/unit/BUILD`.
- Files carry the Apache 2.0 "Copyright 2026 Intrinsic Innovation LLC" header.

## Architecture

Two separate deliverables:

1. **`//:omts_solution`** (root `BUILD`): an `intrinsic_solution` declaring skills, hardware modules, services (ICON, motion planner, NVIDIA pose estimator with FoundationPose and SAM 3, Gazebo), scene models from `models/`, and `object_world_updates` from `configs/<cell>/`. The cell is chosen at build time by the `//:setup` string flag (`omts` | `lab_bb_01`), and the BUILD uses `select()` on `:is_lab_bb_01` everywhere. The `omts` cell's CNC enclosure and Schunk vise were replaced by a printer; its `app_config.yaml` still describes the CNC machine. The root `BUILD` also defines `//:rebot_solution`, the reBot printer-tending cell (`configs/rebot/`), whose pose estimator models are opt-in via `--//:perception_models`. `configs/kr_10/` is a stub that is deliberately not wired in. Some assets are prebuilt bundles downloaded from this repo's GitHub Releases (`bazel/gh_release.bzl`, `imported_asset_bundle`).
2. **`//src:omts_app`** (`src/main.py`): connects over gRPC, loads `configs/<cell>/app_config.yaml` into frozen dataclasses (`src/core/config.py`, missing keys raise `KeyError`), builds hardware adapters and an infeed strategy, assembles **one** `bt.BehaviorTree`, and submits it with a single `solution.executive.run(tree)` (or, with `--save_process`, stores it on the cluster as a process asset). By config the tree can start by syncing the belief world's joints from ICON (`robot.sync_joints`) and wrap the cycles in the printer door's opening and closing trees (`cycle.with_door`, `research/CLUSTER_DOOR_CYCLE.md`).

Layers in `src/`:
- `core/`: domain models, enums, config, infeed strategies (`PerceptionInfeedStrategy` / `GridInfeedStrategy`). **Must not import `intrinsic.*`.**
- `hardware/`: stateless adapters: `Robot` (a concrete class, no interface), plus `RobotiqGripper`/`DioGripper`, `DioCncMachine` and `OrbbecVision` behind `GripperInterface`/`CncMachineInterface`/`VisionInterface`. Grasp planning sits behind `GraspPlannerInterface` (`grasping.py`); `grasp_planners.py` builds the backend selected by the `grasp.planner` config key (`cuboid_center` → `None`, letting perception publish the frames itself; `moveit` → `MoveItGraspPlanner` from `third_party/intrinsic_moveit/`). Each adapter takes `solution` plus its config dataclass and returns SBL `bt.Task`/`bt.Sequence` nodes. Nothing runs at construction time.
- `behaviors/`: five subtree builders (pick → load_machine → machining → unload_machine → return_infeed), composed in `machine_tending_bt.py` and wrapped in `bt.Loop` (`num_cycles` 1, N, or 0 for continuous). `motions.py` holds shared motion primitives (move-to-frame, compliant touchdown via `move_to_contact`, relative `-Z` retract).
- `utils/`: helpers. `dynamic_frame_calculator.py` is special: `load_python_script()` ships its **entire module source** into a `bt.PythonScript` that runs inside the executive. It may therefore only import things available there (stdlib, `intrinsic.*`), never `src.*`.

### Invariants to preserve (see `docs/ARCHITECTURE.md`)

- `AppConfig.machine` is optional (`None` for `lab_bb_01`). Every subtree must omit door/vise/cycle nodes at build time when it is `None`.
- Never disable collision checking globally. Contact and close-proximity segments add targeted `CollisionRule` exclusions (e.g. gripper↔workpiece, workpiece/gripper↔`schunk_egp_64nnb`).
- `update_world` locks the whole world (`lock_the_universe`). Door/vise actuation, which syncs belief-world joints via `update_world`, must run in a `bt.Sequence` before `move_robot`, never in `bt.Parallel`, or you get executive error 18201.
- DIO-based adapters bind ADIO resources only via `resolve_adio_resource()` (it filters on `Icon2AdioPart`).
- `apply_scene_updates` writes the belief world. Gazebo's `sim_world` changes only with `--reset_sim`.

### Configs

`configs/<cell>/app_config.yaml` holds runtime parameters. `*.updates.pbtxt` files are `ObjectWorldUpdates` (attachments, base alignment, named frames like `view`, `machine_approach`, `vise_pre_place`). `*.textproto` files are service configs. `tests/unit/test_world_configs` schema-validates all `.pbtxt`/`.textproto` under `configs/`, so new config files get checked automatically. `//tools/jogging:store_frame` rewrites `scene.updates.pbtxt` in place.

## Commits

Sign off every commit with `git commit -s`. The DCO check blocks PRs unless each non-merge commit has a `Signed-off-by` line matching its author's name and email, so check that `git config user.name` and `user.email` match the identity you want on the commit. Don't sign off a commit on behalf of another author without their agreement.

## CI escape hatch

A PR description containing a line `FORCE_SUBMIT=TRUE` skips the Bazel build/test job. Lint still runs. Use it only for changes that cannot affect the build.
