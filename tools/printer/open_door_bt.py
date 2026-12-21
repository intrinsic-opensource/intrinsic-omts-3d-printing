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

"""Opens the printer door with one behavior tree of installed skills.

Only the pinch gripper adapter's short dwell after each gripper command is not a
skill (a PythonScript sleep).

The tree is src/behaviors/open_door.py's (look at the marker, locate the
printer, generate the arc frames with ai.omts.generate_arc_frames, grasp the D
handle, swing the door, longest plannable swing first, release and back off),
built from the `door` section of the cell config. This tool only builds it,
runs it (or dumps it) and reports the door angle it reached.

It moves the arm, so it is meant for simulation (real-printer behavior is
unverified). Make sure the door is closed when it starts: the tree plans from
the closed door. Before a run it checks:

* in simulation, the belief door joint and Gazebo's door (the simulation
  oracle, read with the gz CLI and the GZ_* environment) are closed (within
  --closed_tol_deg). If Gazebo cannot be read, it runs only with
  --door_is_closed, the operator's word that the door is closed;
* on a non-simulated deployment it refuses unless given both --allow_real and
  --door_is_closed: a real printer has no door sensor, so its angle cannot be
  measured and only the operator can make sure the door is closed. With both
  flags it writes the belief door joint closed (a belief-world write, no
  motion) before running, since the last run's update_world left it open.

After the run it reports the door angle against the target (within
--reach_tol_deg). In simulation that is Gazebo's measured angle when Gazebo
can be read, else the belief; on a real cell it is the belief, which is the
angle the tree commanded, not a measurement.

  bazel run //tools/printer:open_door_bt -- --address=localhost:17080
  bazel run //tools/printer:open_door_bt -- --dump=/tmp/open_door.textproto

--dump writes the tree as a text BehaviorTree proto and runs nothing; --no_run
builds the tree against the deployed skills and prints its outline.

--stop_after=locate|approach runs the same tree cut short (look and locate;
or up to the grasp with the jaws open, then back off), ending at
`door.home_joint_configuration` when the config has one; the door is not
swung and the report only says where it stopped. --speed_scale overrides
`robot.speed_scale` for this run (every move at that fraction of the arm's
velocity and acceleration limits).

Exit codes: 0 the door reached the target (within --reach_tol_deg); 1 the
tree failed; 2 invalid flags (checked before connecting); 3 the tree succeeded
but the door stopped below the target (a shorter fallback arc, or the door did
not follow); 4 refused before running (door not closed, Gazebo unreadable, or a
real cell without the opt-in flags); 6 setup failed before anything moved
(config, connection, tree build, printer or door joint missing).
"""

import argparse
import dataclasses
import math
import os
import pathlib
import sys
from collections.abc import Sequence
from typing import Any

from google.protobuf import text_format
from intrinsic.executive.proto import behavior_tree_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments, execution

from src.behaviors.open_door import (
  STOP_POINTS,
  BeliefOpenWidthGripper,
  build_open_door_tree,
)
from src.core.config import AppConfig, DoorConfig, load_app_config
from src.hardware.gripper import GripperInterface, build_gripper
from src.hardware.robot import Robot
from tools.printer import sync_door

TREE_NAME = "Open the printer door"

EXIT_TREE_FAILED = 1
EXIT_BAD_ARGS = 2
EXIT_BELOW_TARGET = 3
EXIT_REFUSED = 4
# Not 5: demo_open_door.sh uses 5 for its own Gazebo check.
EXIT_SETUP_FAILED = 6

# Upper bounds of the tolerances: a closed door is within a few degrees of 0,
# and a reach tolerance much wider than the gaps between the fallback arcs
# (115, 90, 60 deg) would count a fallback as the target.
MAX_CLOSED_TOL_DEG = 5.0
MAX_REACH_TOL_DEG = 20.0


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--config", default="configs/rebot/app_config.yaml")
  parser.add_argument(
    "--target_deg",
    type=float,
    default=None,
    help="Override door.target_deg (fallback angles beyond it are skipped).",
  )
  parser.add_argument(
    "--stop_after",
    choices=STOP_POINTS,
    default=STOP_POINTS[-1],
    help=(
      "End the tree early: after locating the printer, or after the approach"
      " to the grasp with the jaws open (then back off); 'swing' (default) is"
      " the whole tree. Either way it ends at door.home_joint_configuration"
      " when the config has one."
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
    "--closed_tol_deg",
    type=float,
    default=2.0,
    help=(
      "How far from 0 deg still counts as closed before the run, in"
      f" [0, {MAX_CLOSED_TOL_DEG:g}]."
    ),
  )
  parser.add_argument(
    "--reach_tol_deg",
    type=float,
    default=2.0,
    help=(
      "How far below the target still counts as reached after the run, in"
      f" [0, {MAX_REACH_TOL_DEG:g}]."
    ),
  )
  # Deprecated alias; it used to set both tolerances.
  parser.add_argument(
    "--tolerance_deg", dest="reach_tol_deg", type=float, help=argparse.SUPPRESS
  )
  parser.add_argument(
    "--door_is_closed",
    action="store_true",
    help=(
      "The operator states they made sure the door is closed. Needed on a"
      " real cell (its door angle cannot be measured), and in simulation"
      " when Gazebo cannot be read."
    ),
  )
  parser.add_argument(
    "--allow_real",
    action="store_true",
    help=(
      "Allow running on a non-simulated deployment (moves the real arm;"
      " unverified). Also needs --door_is_closed."
    ),
  )
  return parser.parse_args(argv)


def bad_args(args: argparse.Namespace) -> str | None:
  """Why the flags are invalid, or None. A NaN would pass every comparison."""
  for flag, value, upper in (
    ("--closed_tol_deg", args.closed_tol_deg, MAX_CLOSED_TOL_DEG),
    ("--reach_tol_deg", args.reach_tol_deg, MAX_REACH_TOL_DEG),
  ):
    if not 0.0 <= value <= upper:  # False for NaN
      return f"{flag} must be in [0, {upper:g}] deg, got {value}."
  scale = args.speed_scale
  if scale is not None and not 0.0 < scale <= 1.0:  # False for NaN
    return f"--speed_scale must be in (0, 1], got {scale}."
  return None


def door_config(config: AppConfig, target_deg: float | None) -> DoorConfig:
  """The config's door section, with the target overridden if given."""
  if config.door is None:
    raise SystemExit(f"Cell '{config.cell_name}' has no 'door' section.")
  if target_deg is None:
    return config.door
  return dataclasses.replace(config.door, target_deg=target_deg)


# The sim reBot gripper's finger joints (models/rebot_b601_rs_gripper), each
# at width / 2.
PINCH_FINGER_JOINTS = ("joint_left", "joint_right")


def build_door_gripper(
  solution: Any, config: AppConfig, door_cfg: DoorConfig
) -> GripperInterface:
  """The cell's gripper adapter (src/hardware/gripper.build_gripper, as
  omts_app's), for the handle: the door's widths, and the fingers' contact
  with the handle's bar excluded when they close on it.

  `door.close_width_m` and `door.open_width_m` replace the `icon_jaws`
  gripper's widths. With the sim's `pinch` gripper, `door.open_width_m` is
  written to the belief fingers after each open (`BeliefOpenWidthGripper`).

  Raises:
      ValueError: `door.close_width_m` is set for a gripper that is not
        `icon_jaws` (no other adapter closes to a width), or
        `door.open_width_m` for one that is neither `icon_jaws` nor `pinch`.
  """
  gripper_cfg = config.gripper
  widths: dict[str, float] = {}
  if door_cfg.close_width_m is not None:
    if gripper_cfg.type != "icon_jaws":
      raise ValueError(
        "door.close_width_m needs an 'icon_jaws' gripper, got"
        f" '{gripper_cfg.type}'."
      )
    widths["close_width_m"] = door_cfg.close_width_m
  open_width = door_cfg.open_width_m
  if open_width is not None:
    if gripper_cfg.type not in ("icon_jaws", "pinch"):
      raise ValueError(
        "door.open_width_m needs an 'icon_jaws' or 'pinch' gripper, got"
        f" '{gripper_cfg.type}'."
      )
    if gripper_cfg.type == "icon_jaws":
      widths["open_width_m"] = open_width
  if widths:
    gripper_cfg = dataclasses.replace(gripper_cfg, **widths)
  handle = f"{door_cfg.printer_object_name}/{door_cfg.handle_entity_name}"
  gripper = build_gripper(solution, gripper_cfg, excluded_objects=(handle,))
  if open_width is not None and gripper_cfg.type == "pinch":
    return BeliefOpenWidthGripper(
      solution,
      gripper,
      object_name=config.robot.tool_object_name,
      joint_names=PINCH_FINGER_JOINTS,
      width_m=open_width,
    )
  return gripper


def build_tree(
  solution: Any,
  config: AppConfig,
  door_cfg: DoorConfig,
  stop_after: str = STOP_POINTS[-1],
) -> bt.BehaviorTree:
  """The door-opening behavior tree for the connected solution."""
  root = build_open_door_tree(
    solution,
    Robot(solution=solution, config=config.robot),
    build_door_gripper(solution, config, door_cfg),
    door_cfg,
    tool_object_name=config.robot.tool_object_name,
    name=TREE_NAME,
    stop_after=stop_after,
  )
  return bt.BehaviorTree(name=TREE_NAME, root=root)


def resolve_output_path(path: str) -> pathlib.Path:
  """A relative path is relative to where `bazel run` was started."""
  out = pathlib.Path(path)
  if out.is_absolute():
    return out
  return pathlib.Path(os.environ.get("BUILD_WORKING_DIRECTORY", ".")) / out


def dump_tree(tree_proto: behavior_tree_pb2.BehaviorTree, path: str) -> str:
  """Writes the tree as a text proto; returns the path written."""
  out = resolve_output_path(path)
  out.parent.mkdir(parents=True, exist_ok=True)
  out.write_text(text_format.MessageToString(tree_proto), encoding="utf-8")
  return str(out)


def outline(
  node: behavior_tree_pb2.BehaviorTree.Node, depth: int = 0
) -> list[str]:
  """One line per node: its name and, for a skill, the skill id."""
  pad = "  " * depth
  kind = node.WhichOneof("node_type") or "?"
  line = f"{pad}{node.name or '(unnamed)'} [{kind}"
  if kind == "task" and node.task.HasField("call_behavior"):
    line += f" {node.task.call_behavior.skill_id}"
  lines = [line + "]"]
  if kind == "sequence":
    children = list(node.sequence.children)
  elif kind == "fallback":
    children = [t.node for t in node.fallback.tries] + list(
      node.fallback.children
    )
  elif kind == "branch":
    # The swings are a chain of Branches: the condition plans a swing, `then`
    # runs it, `else` is the next shorter swing (or the release and fail).
    children = [node.branch.then, getattr(node.branch, "else")]
  else:
    children = []
  for child in children:
    lines += outline(child, depth + 1)
  return lines


def door_angle_deg(solution: Any, door_cfg: DoorConfig) -> float:
  """The belief door angle, degrees open."""
  printer = solution.world.get_kinematic_object(door_cfg.printer_object_name)
  names = list(printer.joint_entity_names)
  q = float(printer.joint_positions[names.index(door_cfg.hinge_joint_name)])
  return math.degrees(door_cfg.hinge_closed_q - q)


def close_belief_door(solution: Any, door_cfg: DoorConfig) -> None:
  """Writes the belief door joint closed; the other printer joints stay."""
  printer = solution.world.get_kinematic_object(door_cfg.printer_object_name)
  names = list(printer.joint_entity_names)
  positions = [float(v) for v in printer.joint_positions]
  positions[names.index(door_cfg.hinge_joint_name)] = door_cfg.hinge_closed_q
  solution.world.update_joint_positions(printer, positions)


def refusal(
  solution: Any, door_cfg: DoorConfig, args: argparse.Namespace
) -> str | None:
  """Why the tree must not start, or None when the door is known closed."""
  if not solution.is_simulated:
    # Never the Gazebo oracle here: a real door has no angle sensor. The
    # belief is not checked either: the last run's update_world left it at
    # the commanded angle, and only the operator knows the door; main()
    # writes it closed on their word.
    if not (args.allow_real and args.door_is_closed):
      return (
        "Not a simulated deployment. The door angle cannot be measured on a"
        " real printer; to run anyway, make sure the door is closed and pass"
        " --allow_real --door_is_closed."
      )
    print(
      "[!] Real cell: the door angle cannot be measured; going by"
      " --door_is_closed (the operator made sure the door is closed)."
    )
    return None
  belief = door_angle_deg(solution, door_cfg)
  if belief > args.closed_tol_deg:
    return (
      f"The belief door is {belief:.1f} deg open; the tree plans from a"
      " closed door. Close the door and reset the belief door joint first"
      " (tools/printer/README.md, Door)."
    )
  gazebo = sync_door.gazebo_door_deg()
  if gazebo is None:
    if not args.door_is_closed:
      return (
        "Cannot read Gazebo's door angle (gz CLI, GZ_PARTITION, GZ_IP,"
        " GZ_RELAY). Fix that, or make sure the door is closed and pass"
        " --door_is_closed."
      )
    print("[-] Gazebo's door angle unavailable; going by --door_is_closed.")
  elif gazebo > args.closed_tol_deg:
    return f"Gazebo's door is {gazebo:.1f} deg open; close it first."
  else:
    print(f"Door closed: belief {belief:.1f} deg, Gazebo {gazebo:.1f} deg.")
  return None


def report(
  solution: Any, door_cfg: DoorConfig, ok: bool, reach_tol_deg: float
) -> int:
  """Prints the door angle reached against the target; the exit code.

  In simulation the code comes from Gazebo's measured angle when it can be
  read: without sync_door the belief only holds the angle the tree planned,
  and stays at 0 if the tree's best-effort belief write failed.
  """
  belief = door_angle_deg(solution, door_cfg)
  target = door_cfg.target_deg
  print(f"Belief door angle: {belief:.1f} deg (target {target:g})")
  if solution.is_simulated:
    gazebo = sync_door.gazebo_door_deg()
    shown = "unavailable" if gazebo is None else f"{gazebo:.1f} deg"
    print(f"Gazebo door angle (simulation oracle): {shown}")
    if gazebo is None:
      angle, source = belief, "the belief (Gazebo unreadable)"
    else:
      angle, source = gazebo, "Gazebo (measured)"
      if abs(belief - gazebo) > reach_tol_deg:
        print(
          f"[-] Belief not updated: the belief door ({belief:.1f} deg) differs"
          f" from Gazebo ({gazebo:.1f} deg); run sync_door to keep it in step."
        )
  else:
    angle, source = belief, "the belief (the commanded angle, not measured)"
    print(
      "[-] Real cell: the belief holds the angle the tree commanded; the"
      " door's real angle cannot be measured."
    )
  print(f"Result from {source}.")
  if not ok:
    return EXIT_TREE_FAILED
  if angle < target - reach_tol_deg:
    print(
      f"[!] The door stopped at {angle:.1f} deg, below the target"
      f" {target:g} deg (a shorter fallback arc ran, or the door did not"
      " follow)."
    )
    return EXIT_BELOW_TARGET
  return 0


def main(argv: Sequence[str] | None = None) -> int:
  args = parse_args(argv)
  bad = bad_args(args)
  if bad is not None:
    print(f"[!] {bad}")
    return EXIT_BAD_ARGS
  # Everything up to the run is setup: nothing has moved yet, so any error
  # gets its own exit code instead of looking like a failed tree.
  try:
    config = load_app_config(args.config)
    if args.speed_scale is not None:
      config = dataclasses.replace(
        config,
        robot=dataclasses.replace(config.robot, speed_scale=args.speed_scale),
      )
    door_cfg = door_config(config, args.target_deg)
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
    if not solution.is_simulated:
      close_belief_door(solution, door_cfg)
      print(
        "[!] Wrote the belief door joint closed, on --door_is_closed (a"
        " belief-world write; nothing moved)."
      )
  except (Exception, SystemExit) as e:  # SystemExit: door_config's message.
    detail = e.code if isinstance(e, SystemExit) else f"{type(e).__name__}: {e}"
    print(f"[!] Setup failed, nothing ran: {detail}")
    return EXIT_SETUP_FAILED
  swing = args.stop_after == STOP_POINTS[-1]
  if swing:
    print(
      f"Opening the door to {door_cfg.target_deg:g} deg (fallbacks"
      f" {list(door_cfg.fallback_deg)}, speed scale"
      f" {config.robot.speed_scale:g})..."
    )
  else:
    print(
      f"Running the door tree up to '{args.stop_after}' (speed scale"
      f" {config.robot.speed_scale:g}); the door is not swung..."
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
