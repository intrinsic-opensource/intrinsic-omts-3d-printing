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

"""Reads, or in simulation sets, the printer door's hinge in a solution.

The default action, status, only reads: it prints the belief door joint and
its angle in degrees (a belief value; a real printer has no door sensor).
open, close and set write the door joint in the belief world and are refused
on a non-simulated deployment, as //tools/world:apply_scene_updates skips
joint writes on real cells: there the belief would no longer match the door.
The angle must be finite and within the hinge limits. After a write it resets
the simulation so Gazebo picks the new position up, the same way
//tools/world:apply_scene_updates --reset_sim does: a reset clones the belief
world into Gazebo's sim_world, which the belief world update alone does not
change. With --//models/printer:hinge=passive the belief write does not move
the door by itself; the reset puts Gazebo at the new angle.
"""

import argparse
import math
import sys
from collections.abc import Sequence

from intrinsic.solutions import deployments

from src.core import door

PRINTER_OBJECT_NAME = "printer"
DOOR_JOINT_NAME = "door_hinge"

# Hinge angles, matching configs/rebot/printer_door_{open,closed}.updates.pbtxt.
DOOR_OPEN_ANGLE = door.Q_LOWER
DOOR_CLOSED_ANGLE = door.Q_UPPER


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
  """Parses command line arguments."""
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument(
    "--address",
    type=str,
    default="localhost:17080",
    help="Solution gRPC address.",
  )
  parser.add_argument(
    "--action",
    choices=["open", "close", "set", "status"],
    default="status",
    help=(
      "status (default): print the joint position only. Simulation only:"
      f" open: {DOOR_OPEN_ANGLE} rad. close: {DOOR_CLOSED_ANGLE} rad."
      " set: --angle or --theta_deg."
    ),
  )
  parser.add_argument(
    "--angle",
    type=float,
    default=None,
    help=(
      "Target angle in radians for --action=set (e.g. 1.57 is about halfway;"
      f" {DOOR_OPEN_ANGLE} is open, {DOOR_CLOSED_ANGLE} is closed)."
    ),
  )
  parser.add_argument(
    "--theta_deg",
    type=float,
    default=None,
    help=(
      "With --action=set: the door angle in degrees (0 closed, 180 open),"
      " instead of --angle. Also prints the belief marker frames against"
      " the door model."
    ),
  )
  parser.add_argument(
    "--reset_sim",
    action=argparse.BooleanOptionalAction,
    default=True,
    help=(
      "In simulation, reset the simulation afterwards so Gazebo shows the new"
      " door position (default: True)."
    ),
  )
  return parser.parse_args(argv)


def target_angle(args: argparse.Namespace) -> float | None:
  """The hinge position (rad) the action asks for; None for status.

  Raises ValueError for a NaN, infinite or out-of-limit angle.
  """
  if args.action == "status":
    return None
  if args.action == "open":
    return DOOR_OPEN_ANGLE
  if args.action == "close":
    return DOOR_CLOSED_ANGLE
  # No default angle: a forgotten one would silently move the belief door and
  # reset the simulation.
  if (args.angle is None) == (args.theta_deg is None):
    raise ValueError("--action=set needs exactly one of --angle, --theta_deg.")
  if args.theta_deg is not None:
    # theta_to_q checks the range but lets NaN through.
    if not math.isfinite(args.theta_deg):
      raise ValueError(f"--theta_deg must be finite, got {args.theta_deg}.")
    return door.theta_to_q(args.theta_deg)
  if not door.Q_LOWER <= args.angle <= door.Q_UPPER:  # False for NaN
    raise ValueError(
      f"--angle must be in [{door.Q_LOWER}, {door.Q_UPPER}] rad, got"
      f" {args.angle}."
    )
  return args.angle


def main(argv: Sequence[str] | None = None) -> int:
  """Reads or sets the printer door joint; returns the exit code."""
  args = parse_args(argv)
  try:
    target = target_angle(args)
  except ValueError as e:
    print(f"ERROR: {e}")
    return 2
  print(f"Connecting to Intrinsic solution at {args.address}...")
  solution = deployments.connect(address=args.address)
  world = solution.world

  object_names = world.list_object_names()
  if PRINTER_OBJECT_NAME not in object_names:
    print(
      f"ERROR: '{PRINTER_OBJECT_NAME}' not found in the belief world."
      f" Available objects: {sorted(object_names)}"
    )
    return 1

  printer = world.get_kinematic_object(PRINTER_OBJECT_NAME)
  names = list(printer.joint_entity_names)
  print(f"Registered joints: {names}")
  print(f"Current positions: {list(printer.joint_positions)}")
  q = float(printer.joint_positions[names.index(DOOR_JOINT_NAME)])
  print(f"Belief door angle: {door.q_to_theta(q):.1f} deg ({q:.4f} rad)")

  if target is None:
    return 0
  if not solution.is_simulated:
    print(
      "ERROR: not a simulated deployment; refusing to write the belief door"
      " joint (a real printer's door is not measured, so the belief would"
      " no longer match it)."
    )
    return 1

  # The printer may have other joints (crank_pivot): change only the door's.
  positions = [float(v) for v in printer.joint_positions]
  positions[names.index(DOOR_JOINT_NAME)] = target
  world.update_joint_positions(printer, positions)
  print(f"[✓] Set belief world door position to {target:.3f} rad.")

  if args.reset_sim:
    if solution.simulator is None:
      print("[-] Warning: no simulator to reset; Gazebo is not updated.")
    else:
      print("[+] Resetting the simulation so Gazebo shows the new position...")
      solution.simulator.reset()
      print("[✓] Simulation reset.")

  printer = world.get_kinematic_object(PRINTER_OBJECT_NAME)
  print(f"Confirmed joint position: {list(printer.joint_positions)}")
  if args.theta_deg is not None or args.action in ("open", "close"):
    check_frames(
      world,
      door.q_to_theta(
        float(printer.joint_positions[names.index(DOOR_JOINT_NAME)])
      ),
    )
  return 0


def check_frames(world, theta_deg: float) -> None:
  """Prints each marker frame's belief position against the door model."""
  printer = getattr(world, PRINTER_OBJECT_NAME)
  print(f"theta {theta_deg:.2f} deg: marker frames in the printer frame")
  worst = 0.0
  for marker_id in sorted(door.MARKERS):
    pose = world.get_transform(printer, getattr(printer, f"aruco_{marker_id}"))
    got = [float(v) for v in pose.translation]
    want = door.marker_in_printer(marker_id, theta_deg)[0]
    err = max(abs(a - b) for a, b in zip(got, want, strict=True))
    worst = max(worst, err)
    print(
      f"  aruco_{marker_id}: belief {[round(v, 4) for v in got]}"
      f" model {[round(v, 4) for v in want]} (max err {err * 1000:.2f} mm)"
    )
  print(f"worst marker frame error {worst * 1000:.2f} mm")


if __name__ == "__main__":
  sys.exit(main())
