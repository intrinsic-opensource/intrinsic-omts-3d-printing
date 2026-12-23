# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Closes the printer door with one behavior tree of installed skills.

The tree is src/behaviors/open_door.py's `build_close_door_tree`: the opening
tree's grasp, at the door's open stop (`door.target_deg`), and its arc run
backwards down to `door.close_release_deg`, then release, back off and home.
It pushes the handle's bar towards the pane
(research/REAL_ARM.md#4-door-open-and-close: on the real door the owner accepted
that the handle may come off).

Make sure the door is open at its stop when it starts: the tree plans from
there. Before a run it checks:

* in simulation, the belief door joint and Gazebo's door (read with the gz
  CLI and the GZ_* environment) are at the target (within --open_tol_deg). If
  Gazebo cannot be read, it runs only with --door_is_open, the operator's word
  that the door is at its stop;
* on a non-simulated deployment it refuses unless given both --allow_real and
  --door_is_open: a real printer has no door sensor. The tree itself writes
  the belief door at the target before the arm moves.

After the run it reports the door angle against the release angle (within
--reach_tol_deg): Gazebo's when it can be read, else the belief (on a real
cell, the commanded angle; the magnet closes the rest, unmeasured).

  bazel run //tools/printer:close_door_bt -- --address=localhost:17080
  bazel run //tools/printer:close_door_bt -- --dump=/tmp/close_door.textproto

--dump writes the tree as a text BehaviorTree proto and runs nothing; --no_run
builds the tree against the deployed skills and prints its outline.
--stop_after=approach goes to the grasp with the jaws open, backs off and
goes home; nothing is pushed. --release_deg overrides `door.close_release_deg`
(on a waypoint; e.g. 80 for a short push). --speed_scale overrides
`robot.speed_scale` for this run.

Exit codes: 0 the door reached the release angle (within --reach_tol_deg); 1
the tree failed; 2 invalid flags (checked before connecting); 3 the tree
succeeded but the door stayed above the release angle; 4 refused before
running (door not at its stop, Gazebo unreadable, or a real cell without the
opt-in flags); 6 setup failed before anything moved.
"""

import argparse
import dataclasses
import sys
from collections.abc import Sequence
from typing import Any

from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments, execution

from src.behaviors.open_door import (
  CLOSE_STOP_POINTS,
  build_close_door_tree,
  build_door_gripper,
  check_close_release,
)
from src.core.config import AppConfig, DoorConfig, load_app_config
from src.hardware.robot import Robot
from tools.printer import sync_door
from tools.printer.open_door_bt import (
  EXIT_BAD_ARGS,
  EXIT_BELOW_TARGET,
  EXIT_REFUSED,
  EXIT_SETUP_FAILED,
  EXIT_TREE_FAILED,
  MAX_REACH_TOL_DEG,
  door_angle_deg,
  dump_tree,
  outline,
)

TREE_NAME = "Close the printer door"
# The tree succeeded but the door stayed above the release angle.
EXIT_ABOVE_RELEASE = EXIT_BELOW_TARGET
# How far from the stop still counts as open at its stop before the run.
MAX_OPEN_TOL_DEG = 5.0


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--config", default="configs/rebot/app_config.yaml")
  parser.add_argument(
    "--release_deg",
    type=float,
    default=None,
    help="Override door.close_release_deg (on one of the arc's waypoints).",
  )
  parser.add_argument(
    "--stop_after",
    choices=CLOSE_STOP_POINTS,
    default=CLOSE_STOP_POINTS[-1],
    help=(
      "'approach': to the grasp with the jaws open, then back off and go"
      " home (nothing is pushed); 'swing' (default) is the whole tree."
    ),
  )
  parser.add_argument(
    "--speed_scale",
    type=float,
    default=None,
    help="Override robot.speed_scale for this run, in (0, 1].",
  )
  parser.add_argument(
    "--dump",
    default=None,
    metavar="PATH",
    help="Write the tree as a text BehaviorTree proto to PATH; do not run.",
  )
  parser.add_argument(
    "--no_run",
    action="store_true",
    help="Build the tree and print its outline; do not run.",
  )
  parser.add_argument(
    "--open_tol_deg",
    type=float,
    default=2.0,
    help=(
      "How far from door.target_deg still counts as open at the stop before"
      f" the run, in [0, {MAX_OPEN_TOL_DEG:g}]."
    ),
  )
  parser.add_argument(
    "--reach_tol_deg",
    type=float,
    default=2.0,
    help=(
      "How far above the release angle still counts as reached after the"
      f" run, in [0, {MAX_REACH_TOL_DEG:g}]."
    ),
  )
  parser.add_argument(
    "--door_is_open",
    action="store_true",
    help=(
      "The operator states the door is open at its stop (door.target_deg)."
      " Needed on a real cell, and in simulation when Gazebo cannot be read."
    ),
  )
  parser.add_argument(
    "--allow_real",
    action="store_true",
    help=(
      "Allow running on a non-simulated deployment (moves the real arm and"
      " pushes the handle). Also needs --door_is_open."
    ),
  )
  return parser.parse_args(argv)


def bad_args(args: argparse.Namespace) -> str | None:
  """Why the flags are invalid, or None. A NaN would pass every comparison."""
  for flag, value, upper in (
    ("--open_tol_deg", args.open_tol_deg, MAX_OPEN_TOL_DEG),
    ("--reach_tol_deg", args.reach_tol_deg, MAX_REACH_TOL_DEG),
  ):
    if not 0.0 <= value <= upper:  # False for NaN
      return f"{flag} must be in [0, {upper:g}] deg, got {value}."
  scale = args.speed_scale
  if scale is not None and not 0.0 < scale <= 1.0:  # False for NaN
    return f"--speed_scale must be in (0, 1], got {scale}."
  return None


def door_config(config: AppConfig, release_deg: float | None) -> DoorConfig:
  """The config's door section, with the release angle overridden if given;
  the release must be one of the arc's waypoints below the stop
  (`check_close_release`)."""
  if config.door is None:
    raise SystemExit(f"Cell '{config.cell_name}' has no 'door' section.")
  door_cfg = config.door
  if release_deg is not None:
    door_cfg = dataclasses.replace(door_cfg, close_release_deg=release_deg)
  check_close_release(door_cfg)
  return door_cfg


def build_tree(
  solution: Any,
  config: AppConfig,
  door_cfg: DoorConfig,
  stop_after: str = CLOSE_STOP_POINTS[-1],
) -> bt.BehaviorTree:
  """The door-closing behavior tree for the connected solution."""
  root = build_close_door_tree(
    solution,
    Robot(solution=solution, config=config.robot),
    build_door_gripper(solution, config, door_cfg),
    door_cfg,
    tool_object_name=config.robot.tool_object_name,
    name=TREE_NAME,
    stop_after=stop_after,
  )
  return bt.BehaviorTree(name=TREE_NAME, root=root)


def refusal(
  solution: Any, door_cfg: DoorConfig, args: argparse.Namespace
) -> str | None:
  """Why the tree must not start, or None when the door is known open at its
  stop."""
  target = door_cfg.target_deg
  if not solution.is_simulated:
    if not (args.allow_real and args.door_is_open):
      return (
        "Not a simulated deployment. The door angle cannot be measured on a"
        f" real printer; to run anyway, make sure the door is open at its"
        f" stop ({target:g} deg) and pass --allow_real --door_is_open."
      )
    print(
      "[!] Real cell: the door angle cannot be measured; going by"
      f" --door_is_open (the operator made sure the door is at {target:g}"
      " deg)."
    )
    return None
  belief = door_angle_deg(solution, door_cfg)
  if abs(belief - target) > args.open_tol_deg:
    return (
      f"The belief door is {belief:.1f} deg open; the tree plans from the"
      f" door at {target:g} deg. Open it first (open_door_bt)."
    )
  gazebo = sync_door.gazebo_door_deg()
  if gazebo is None:
    if not args.door_is_open:
      return (
        "Cannot read Gazebo's door angle (gz CLI, GZ_PARTITION, GZ_IP,"
        " GZ_RELAY). Fix that, or make sure the door is open at its stop"
        " and pass --door_is_open."
      )
    print("[-] Gazebo's door angle unavailable; going by --door_is_open.")
  elif abs(gazebo - target) > args.open_tol_deg:
    return f"Gazebo's door is {gazebo:.1f} deg open, not {target:g}."
  else:
    print(f"Door open: belief {belief:.1f} deg, Gazebo {gazebo:.1f} deg.")
  return None


def report(
  solution: Any, door_cfg: DoorConfig, ok: bool, reach_tol_deg: float
) -> int:
  """Prints the door angle reached against the release angle; the exit
  code (from Gazebo's measured angle when it can be read)."""
  belief = door_angle_deg(solution, door_cfg)
  release = door_cfg.close_release_deg
  print(f"Belief door angle: {belief:.1f} deg (release at {release:g})")
  if solution.is_simulated:
    gazebo = sync_door.gazebo_door_deg()
    shown = "unavailable" if gazebo is None else f"{gazebo:.1f} deg"
    print(f"Gazebo door angle (simulation oracle): {shown}")
    if gazebo is None:
      angle, source = belief, "the belief (Gazebo unreadable)"
    else:
      angle, source = gazebo, "Gazebo (measured)"
  else:
    angle, source = belief, "the belief (the commanded angle, not measured)"
    print(
      "[-] Real cell: the belief holds the angle the tree commanded; below"
      " it the magnet closes the door, unmeasured."
    )
  print(f"Result from {source}.")
  if not ok:
    return EXIT_TREE_FAILED
  if angle > release + reach_tol_deg:
    print(
      f"[!] The door stayed at {angle:.1f} deg, above the release angle"
      f" {release:g} deg."
    )
    return EXIT_ABOVE_RELEASE
  return 0


def main(argv: Sequence[str] | None = None) -> int:
  args = parse_args(argv)
  bad = bad_args(args)
  if bad is not None:
    print(f"[!] {bad}")
    return EXIT_BAD_ARGS
  try:
    config = load_app_config(args.config)
    if args.speed_scale is not None:
      config = dataclasses.replace(
        config,
        robot=dataclasses.replace(config.robot, speed_scale=args.speed_scale),
      )
    door_cfg = door_config(config, args.release_deg)
    solution = deployments.connect(address=args.address)
    tree = build_tree(solution, config, door_cfg, args.stop_after)
    if args.dump is not None:
      print(f"Wrote {dump_tree(tree.proto, args.dump)}")
      return 0
    if args.no_run:
      print("\n".join(outline(tree.proto.root)))
      return 0
    reason = refusal(solution, door_cfg, args)
    if reason is not None:
      print(f"[!] Not running: {reason}")
      return EXIT_REFUSED
  except (Exception, SystemExit) as e:  # SystemExit: door_config's message.
    detail = e.code if isinstance(e, SystemExit) else f"{type(e).__name__}: {e}"
    print(f"[!] Setup failed, nothing ran: {detail}")
    return EXIT_SETUP_FAILED
  swing = args.stop_after == CLOSE_STOP_POINTS[-1]
  if swing:
    print(
      f"Closing the door from {door_cfg.target_deg:g} to"
      f" {door_cfg.close_release_deg:g} deg (speed scale"
      f" {config.robot.speed_scale:g})..."
    )
  else:
    print(
      f"Running the closing tree up to '{args.stop_after}' (speed scale"
      f" {config.robot.speed_scale:g}); the door is not pushed..."
    )
  ok = True
  try:
    solution.executive.run(tree)
  except execution.ExecutionFailedError as e:
    ok = False
    print(f"[!] The tree failed: {e}")
  if not swing:
    if ok:
      print(f"Stopped after '{args.stop_after}', as asked.")
      return 0
    return EXIT_TREE_FAILED
  return report(solution, door_cfg, ok, args.reach_tol_deg)


if __name__ == "__main__":
  sys.exit(main())
