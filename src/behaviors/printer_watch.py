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

"""Watches every registered printer and opens the door of the one that is ready.

One skill call per printer, never a skill that knows several: for each printer
registered with `tools/printer/setup_printer` the tree holds one
`ai.omts.read_printer_status` call bound to that printer's PrusaLink service
instance, and this loop (not the skill) goes through them.

    Loop (forever, or `max_cycles` times)
      for each printer, in order:
        read_printer_status(printer = its instance)       [a failing read is skipped]
        if connected, finished, of a known job not yet handled, and the
           service has an unload bed height the bed is not at:
          lower_printer_bed (hot or not: it cools meanwhile) [a failed move
                                                  marks the job handled]
        if connected and ready_for_unload and its job is not yet handled:
          either: open the door (the printer's own marker id must be found)
                  then remember the job as handled
          or:     remember the job as handled and go on   [a failed unload is
                  not retried: the operator looks at it]
      dwell `poll_seconds`

Each printer has its own door marker id (setup_printer keeps them unique). The
look step detects only that id, so a marker that is not found means this is not
the printer the arm is in front of: the printer is skipped, the door stays shut.
The marker's pose in the printer frame is the one configured for the door's
first marker, reused for every printer: each printer's handle (design G)
carries its marker on the same plate, at the same place. "Handled" is the job id the printer reported, kept on the blackboard
per printer, so one finished print is unloaded once however long its bed stays
cool.

Only the door is wired in for now. Taking the part out, the outfeed and closing
the door come later (research/HANDOFF.md 5f.12): until then the door must be
closed by hand before the next unload.
"""

import dataclasses
from collections.abc import Sequence
from typing import Any

from intrinsic.solutions import behavior_tree as bt

from src.behaviors.open_door import build_open_door_tree
from src.core.config import DoorConfig
from src.core.printer_profiles import PrinterRef
from src.hardware.gripper import GripperInterface
from src.hardware.robot import Robot
from src.utils.script_utils import create_dwell_task

MAX_POLL_SECONDS = 3600.0


def handled_key(printer: PrinterRef) -> str:
  """The blackboard key holding the last job id handled for `printer`."""
  return f"handled_job_{printer.instance}"


def _noop(name: str) -> bt.Node:
  """A node that always succeeds (an else branch with nothing to do)."""
  return bt.Data(blackboard_key="watch_noop", cel_expression="true", name=name)


def door_config_for(door_cfg: DoorConfig, printer: PrinterRef) -> DoorConfig:
  """`door_cfg` looking for `printer`'s marker id at the configured pose."""
  return dataclasses.replace(
    door_cfg,
    markers=(dataclasses.replace(door_cfg.markers[0], id=printer.marker_id),),
  )


def build_printer_subtree(
  solution: Any,
  robot: Robot,
  gripper: GripperInterface,
  door_cfg: DoorConfig,
  printer: PrinterRef,
  *,
  tool_object_name: str = "gripper",
) -> bt.Node:
  """Reads one printer and, if it is ready and not yet handled, opens its door."""
  status = solution.skills.ai.omts.read_printer_status(
    printer=solution.resources[printer.instance],
    _with_recommended_config=False,
  )
  result = status.result
  handled = handled_key(printer)
  job = str(result.printer_status.job_id)
  printer_status = result.printer_status
  # An unset unload_bed_z_mm reads 0: the service does not check the bed. A
  # print of unknown job is left alone (it is never unloaded either).
  bed_down = bt.Blackboard(
    f"{result.connected} && {printer_status.print_finished}"
    f" && has({printer_status.job_id})"
    f" && {printer_status.unload_bed_z_mm} > 0.0"
    f" && !{printer_status.bed_at_unload_height} && {job} != {handled}"
  )
  lower = solution.skills.ai.omts.lower_printer_bed(
    printer=solution.resources[printer.instance],
    # The skill reads again: the bed moves only for the job just read.
    expected_job_id=printer_status.job_id,
    _with_recommended_config=False,
  )
  lower_bed = bt.Branch(
    name=f"{printer.name}: bed to lower?",
    if_condition=bed_down,
    then_child=bt.Fallback(
      name=f"{printer.name}: lower the bed or give up",
      children=[
        bt.Task(action=lower, name=f"{printer.name}: lower_printer_bed"),
        bt.Data(
          blackboard_key=handled,
          cel_expression=job,
          name=f"{printer.name}: bed move failed, not retried",
        ),
      ],
    ),
    else_child=_noop(f"{printer.name}: bed as it is"),
  )
  ready = bt.Blackboard(
    f"{result.connected} && {result.ready_for_unload} && {job} != {handled}"
  )
  remember = bt.Data(
    blackboard_key=handled,
    cel_expression=job,
    name=f"{printer.name}: remember the job as handled",
  )
  unload = bt.Sequence(
    name=f"{printer.name}: unload",
    children=[
      build_open_door_tree(
        solution,
        robot,
        gripper,
        door_config_for(door_cfg, printer),
        tool_object_name=tool_object_name,
        name=f"{printer.name}: open the door (marker {printer.marker_id})",
      ),
      # Later: take the part out, outfeed, close the door.
      remember,
    ],
  )
  give_up = bt.Sequence(
    name=f"{printer.name}: unload failed, not retried",
    children=[
      bt.Data(
        blackboard_key=handled,
        cel_expression=job,
        name=f"{printer.name}: remember the failed job",
      )
    ],
  )
  return bt.Fallback(
    name=f"{printer.name}: read and unload if ready",
    children=[
      bt.Sequence(
        name=f"{printer.name}: read the status",
        children=[
          bt.Task(action=status, name=f"{printer.name}: read_printer_status"),
          lower_bed,
          bt.Branch(
            name=f"{printer.name}: ready and not yet handled?",
            if_condition=ready,
            then_child=bt.Fallback(
              name=f"{printer.name}: unload or give up",
              children=[unload, give_up],
            ),
            else_child=_noop(f"{printer.name}: nothing to do"),
          ),
        ],
      ),
      # The status read failed (the service is down): skip this printer.
      _noop(f"{printer.name}: unreadable, skipped"),
    ],
  )


def build_watch_printers_tree(
  solution: Any,
  robot: Robot,
  gripper: GripperInterface,
  door_cfg: DoorConfig,
  printers: Sequence[PrinterRef],
  *,
  tool_object_name: str = "gripper",
  poll_seconds: float = 5.0,
  max_cycles: int = 0,
  name: str = "Watch the printers",
) -> bt.Node:
  """The watch loop (see the module docstring); wrap in `bt.BehaviorTree`.

  Args:
      solution: Connected SBL solution.
      robot: Robot adapter of the arm.
      gripper: Gripper adapter.
      door_cfg: The door section; its first marker's pose is used for every
        printer, with that printer's marker id.
      printers: The registered printers (`load_printer_refs`).
      tool_object_name: World object of the gripper.
      poll_seconds: Pause after going through every printer once.
      max_cycles: Passes through the printers before the tree ends; 0 is
        until the operation is stopped.
      name: Name of the returned Sequence.

  Raises:
      ValueError: no printers, a clash of marker ids or instances, a bad
        poll time or cycle count, or a door config without markers or
        detection (the marker is how the printer is verified).
  """
  if not printers:
    raise ValueError("no printers registered: run setup_printer first")
  if not 0 < poll_seconds <= MAX_POLL_SECONDS:
    raise ValueError(f"poll_seconds must be in (0, {MAX_POLL_SECONDS:g}]")
  if max_cycles < 0:
    raise ValueError("max_cycles must be >= 0 (0 is until stopped)")
  if not door_cfg.detect or not door_cfg.markers:
    raise ValueError(
      "watching printers needs door.detect: true and a door marker: the"
      " marker id is what tells which printer the arm is in front of"
    )
  for label, values in (
    ("instance", [p.instance for p in printers]),
    ("marker id", [p.marker_id for p in printers]),
    ("name", [p.name for p in printers]),
  ):
    if len(set(values)) != len(values):
      raise ValueError(f"two printers have the same {label}")
  init = [
    bt.Data(
      blackboard_key=handled_key(p),
      cel_expression="-1",
      name=f"{p.name}: no job handled yet",
    )
    for p in printers
  ]
  once = bt.Sequence(
    name="Go through the printers once",
    children=[
      *[
        build_printer_subtree(
          solution,
          robot,
          gripper,
          door_cfg,
          p,
          tool_object_name=tool_object_name,
        )
        for p in printers
      ],
      create_dwell_task(
        poll_seconds, task_name=f"Wait {poll_seconds:g} s before the next pass"
      ),
    ],
  )
  return bt.Sequence(
    name=name,
    children=[
      *init,
      bt.Loop(max_times=max_cycles, do_child=once, name="Watch loop"),
    ],
  )
