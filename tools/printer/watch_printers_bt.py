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

"""Watches the registered printers and opens the door of the one that is ready.

Reads the printers registered with `setup_printer` (its folder:
--profile_dir, $OMTS_PRINTERS_DIR, or ~/.config/omts/printers), checks that the
deployed solution has a PrusaLink service instance for each (deploy again after
registering one), and runs the watch loop of src/behaviors/printer_watch.py: it
reads each printer's status with `ai.omts.read_printer_status`, lowers a
finished print's bed with `ai.omts.lower_printer_bed` when the printer service
has an unload bed height (the skill must be deployed: deploy again after
updating), and for the first one that is connected, finished, cool (bed
lowered) and not yet handled, finds that
printer's own door marker and opens the door (simulation only: real-printer
behavior is unverified).

  bazel run //tools/printer:watch_printers_bt -- --no_run      # the tree, no run
  bazel run //tools/printer:watch_printers_bt                  # until Ctrl-C
  bazel run //tools/printer:watch_printers_bt -- --cycles=1    # one pass
  bazel run //tools/printer:watch_printers_bt -- --report      # what it did
  bazel run //tools/printer:watch_printers_bt -- --stop        # stop a run

Only the door is wired in: taking the part out, the outfeed and closing the
door come later, so close the door by hand before the next unload. Exit codes:
0 ran (or stopped with Ctrl-C), 1 the tree failed, 2 bad flags, 4 refused (door
not known closed, or not a simulation), 6 setup failed, 7 no usable printers.
"""

import argparse
import math
import signal
import sys
from collections.abc import Sequence
from typing import Any

from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments, execution

from src.behaviors.printer_watch import build_watch_printers_tree
from src.core.config import load_app_config
from src.core.printer_profiles import (
  PrinterProfileError,
  PrinterRef,
  load_printer_refs,
  printers_dir,
)
from src.hardware.robot import Robot
from tools.printer import open_door_bt

TREE_NAME = "Watch the printers"
EXIT_TREE_FAILED = 1
EXIT_BAD_ARGS = 2
EXIT_REFUSED = 4
EXIT_SETUP_FAILED = 6
EXIT_NO_PRINTERS = 7


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument("--config", default="configs/rebot/app_config.yaml")
  parser.add_argument(
    "--profile_dir",
    default=None,
    help="the printers folder (default $OMTS_PRINTERS_DIR, then"
    " ~/.config/omts/printers)",
  )
  parser.add_argument(
    "--poll_seconds",
    type=float,
    default=5.0,
    help="pause after going through every printer once",
  )
  parser.add_argument(
    "--cycles",
    type=int,
    default=0,
    help="passes through the printers before ending; 0 is until Ctrl-C",
  )
  parser.add_argument(
    "--report",
    action="store_true",
    help="print what each printer's part of the current or last operation"
    " did (states of its nodes); do not run",
  )
  parser.add_argument(
    "--stop",
    action="store_true",
    help="cancel a running watch operation (only one of this tool's); do not"
    " run",
  )
  parser.add_argument("--dump", default=None, metavar="PATH")
  parser.add_argument("--no_run", action="store_true")
  parser.add_argument("--closed_tol_deg", type=float, default=2.0)
  parser.add_argument("--door_is_closed", action="store_true")
  parser.add_argument("--allow_real", action="store_true")
  return parser.parse_args(argv)


def bad_args(args: argparse.Namespace) -> str | None:
  if not (math.isfinite(args.poll_seconds) and 0 < args.poll_seconds <= 3600):
    return f"--poll_seconds must be in (0, 3600], got {args.poll_seconds}."
  if args.cycles < 0:
    return f"--cycles must be >= 0, got {args.cycles}."
  if not 0.0 <= args.closed_tol_deg <= open_door_bt.MAX_CLOSED_TOL_DEG:
    return (
      f"--closed_tol_deg must be in [0, {open_door_bt.MAX_CLOSED_TOL_DEG:g}]."
    )
  return None


def _children(node: Any) -> list[Any]:
  """The child nodes of a behavior tree node proto, in execution order."""
  children = list(node.sequence.children) + [
    t.node for t in node.fallback.tries
  ]
  if node.HasField("loop"):
    children.append(node.loop.do)
  if node.HasField("branch"):
    children += [node.branch.then, getattr(node.branch, "else")]
  if node.HasField("selector"):
    children += [branch.node for branch in node.selector.branches]
  return children


def printer_report(root: Any, printers: Sequence[PrinterRef]) -> list[str]:
  """One line per node of each printer's subtree that has run (or is running).

  `root` is the root node proto of the executed tree: its nodes carry the
  state the executive left them in. A printer's nodes all start with its name
  and a colon.
  """
  state_name = type(root).State.Name
  lines = []
  stack = [root]
  nodes = []
  while stack:
    node = stack.pop()
    nodes.append(node)
    stack.extend(reversed(_children(node)))
  for printer in printers:
    lines.append(f"{printer.name} (marker {printer.marker_id}):")
    prefix = f"{printer.name}: "
    mine = [
      n for n in nodes if n.name.startswith(prefix) and n.state not in (0, 1)
    ]
    if not mine:
      lines.append("  nothing ran yet")
    for n in mine:
      lines.append(f"  {state_name(n.state):<10} {n.name[len(prefix) :]}")
  return lines


def missing_instances(
  solution: Any, printers: Sequence[PrinterRef]
) -> list[str]:
  """The printers whose service instance the deployed solution lacks."""
  deployed = set(dir(solution.resources))
  return [p.instance for p in printers if p.instance not in deployed]


def main(argv: Sequence[str] | None = None) -> int:
  args = parse_args(argv)
  bad = bad_args(args)
  if bad is not None:
    print(f"[!] {bad}")
    return EXIT_BAD_ARGS
  folder = printers_dir(args.profile_dir)
  try:
    printers = load_printer_refs(folder)
  except PrinterProfileError as e:
    print(f"[!] {e}")
    return EXIT_NO_PRINTERS
  if not printers:
    print(f"[!] No printers registered in {folder}: run setup_printer first.")
    return EXIT_NO_PRINTERS
  try:
    config = load_app_config(args.config)
    door_cfg = open_door_bt.door_config(config, None)
    solution = deployments.connect(address=args.address)
    if args.stop:
      if not solution.executive.has_operation:
        print("The executive has no operation.")
        return 0
      operation = solution.executive.operation
      if operation.done:
        print("The last operation is already done.")
      elif operation.metadata.behavior_tree.name != TREE_NAME:
        print(
          "[!] The running operation is not a printer watch (its tree is"
          f" {operation.metadata.behavior_tree.name!r}); not touching it."
        )
        return EXIT_REFUSED
      else:
        solution.executive.cancel()
        print("Cancelled the printer watch.")
      root = solution.executive.operation.metadata.behavior_tree.root
      print("\n".join(printer_report(root, printers)))
      return 0
    if args.report:
      if not solution.executive.has_operation:
        print("[!] The executive has no operation.")
        return EXIT_SETUP_FAILED
      root = solution.executive.operation.metadata.behavior_tree.root
      print("\n".join(printer_report(root, printers)))
      return 0
    absent = missing_instances(solution, printers)
    if absent:
      print(
        f"[!] The deployed solution has no service instance {absent}: deploy"
        " again so it picks the printers up (setup_printer prints the command)."
      )
      return EXIT_NO_PRINTERS
    tree = bt.BehaviorTree(
      name=TREE_NAME,
      root=build_watch_printers_tree(
        solution,
        Robot(solution=solution, config=config.robot),
        open_door_bt.build_door_gripper(solution, config, door_cfg),
        door_cfg,
        printers,
        tool_object_name=config.robot.tool_object_name,
        poll_seconds=args.poll_seconds,
        max_cycles=args.cycles,
        name=TREE_NAME,
      ),
    )
    if args.dump is not None:
      print(f"Wrote {open_door_bt.dump_tree(tree.proto, args.dump)}")
      return 0
    if args.no_run:
      print("\n".join(open_door_bt.outline(tree.proto.root)))
      return 0
    reason = open_door_bt.refusal(solution, door_cfg, args)
    if reason is not None:
      print(f"[!] Not running: {reason}")
      return EXIT_REFUSED
    if not solution.is_simulated:
      open_door_bt.close_belief_door(solution, door_cfg)
  except (Exception, SystemExit) as e:  # SystemExit: door_config's message.
    detail = e.code if isinstance(e, SystemExit) else f"{type(e).__name__}: {e}"
    print(f"[!] Setup failed, nothing ran: {detail}")
    return EXIT_SETUP_FAILED
  # A run started from a background shell inherits "ignore SIGINT", and a
  # `kill` sends SIGTERM: both must cancel the operation, as Ctrl-C does.
  signal.signal(signal.SIGINT, signal.default_int_handler)
  signal.signal(signal.SIGTERM, signal.default_int_handler)
  names = ", ".join(f"{p.name} (marker {p.marker_id})" for p in printers)
  print(f"Watching {names}; Ctrl-C stops.")
  try:
    solution.executive.run(tree)
  except execution.ExecutionFailedError as e:
    print(f"[!] The tree failed: {e}")
    return EXIT_TREE_FAILED
  except KeyboardInterrupt:
    if solution.executive.has_operation:
      operation = solution.executive.operation
      if not operation.done:
        solution.executive.cancel()
    print("Stopped.")
  if solution.executive.has_operation:
    root = solution.executive.operation.metadata.behavior_tree.root
    print("\n".join(printer_report(root, printers)))
  return 0


if __name__ == "__main__":
  sys.exit(main())
