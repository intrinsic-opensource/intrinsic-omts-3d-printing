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


"""Finds the printer, takes the part off its bed and closes its door (simulation).

Run against a deployed reBot cell with the unload layout and the wrist D415:

  bazel run //:rebot_solution -c opt --//:camera=realsense \
    --//models/printer:layout=unload --//models/printer:door=closed \
    --//models/printer:hinge=self_closing -- --address=localhost:17080
  bazel run //tools/printer:unload_printer -- --address=localhost:17080

It runs one operation per step and checks the result before the next one
(tools/printer/unload_flow.py has the steps, the checks and their limits):

  restore        reset to the initial world (belief and Gazebo); check the arm
                 is at the start, the door closed, nothing held, the outfeed
                 spot free; then forget the printer and the parts (belief only)
  scan           look for the door's marker from the scan poses
  spawn_printer  put the printer where it was measured, door closed
  status         read the printer's status (door shut, arm outside): lower a
                 finished print's bed once, wait while it prints or cools
                 (--wait_ready_min), go on only when ready to unload
  open_door      open the door (no marker step: the printer was just measured)
  look           look at the bed and locate which known part is there; refuse
                 a part the arm cannot take (outside the usable region, or
                 lying on its side)
  spawn_part     put that part into the belief world as `unload_part`
  pick           grasp it, lift it 20 mm straight up, take it 200 mm level
                 out of the printer (along the printer's +y)
  place          set it down at the outfeed spot
  find_handle    look for the open door's handle; above 122 deg the arm
                 cannot close it: stop before touching it (exit 23)
  guide_door     plan the grasp and the closing arc at the pre-grasp (nothing
                 touched before a plan; the door re-measured just before the
                 grasp), then guide the door from its measured angle to a few
                 degrees
  release_door   let go (always, once the grasp started), back off, park

Before every operation from the door's opening on, also after a failure, the
door's measured angle (Gazebo, the simulation oracle) is written to the belief
world. With --real_arm nothing is measured: the door is assumed where each
step leaves it (the camera's handle angle before closing; shut once let go,
the self-closing hinge), and the checks against Gazebo are skipped. Without
it, Gazebo must be readable: needs the gz CLI and GZ_PARTITION=intrinsic_sim,
GZ_IP and GZ_RELAY as for sync_door, and nothing falls back on the belief
world.
Ctrl-C or SIGTERM cancels the running operation (and still lets go of the
door's handle when the arm may hold it). There is no resume: a run always
starts again from the restore.

Exit codes: 0 done (or stopped by --stop_after); 2 invalid flags; 3 the config
still has placeholders; 4 refused (not a simulated deployment, or the
executive is busy); 6 setup failed before anything ran; 10 restore or its
checks, 11 scan, 12 spawn_printer, 13 status, 14 open_door, 15 look,
16 spawn_part, 17 pick, 18 place, 19 find_handle, 20 guide_door,
21 release_door; 22 the arm let go but the door did not close (left at the
printed angle); 23 the door is open too wide for the arm to close (close it
by hand; the arm did not touch it); 130 interrupted.
"""

import argparse
import contextlib
import dataclasses
import signal
import sys
import time
from collections.abc import Callable, Sequence
from typing import Any

from google.protobuf import any_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments, worlds

from src.behaviors import explore_unload, open_door
from src.behaviors.open_door import (
  build_guide_door_tree,
  build_open_door_tree,
  build_release_door_tree,
)
from src.behaviors.outfeed import build_release_to_outfeed_subtree
from src.core import door, poses
from src.core.config import (
  AppConfig,
  DoorConfig,
  UnloadPartConfig,
  load_app_config,
)
from src.core.printer_profiles import PrinterProfileError, load_printer_refs
from src.hardware.gripper import build_gripper
from src.hardware.robot import Robot
from src.utils.execution_utils import (
  OperationError,
  deferred_interrupts,
  run_operation,
)
from tools.printer import sync_door
from tools.printer import unload_flow as flow

REQUIRED_SKILLS = (
  ("intrinsic", "create_object"),
  ("intrinsic", "update_world"),
  ("intrinsic", "move_robot"),
  ("intrinsic", "preplan_motion"),
  ("omts", "detect_aruco_markers"),
  ("omts", "generate_arc_frames"),
  ("omts", "plan_cuboid_grasp"),
  ("omts", "locate_known_part"),
  ("omts", "locate_door_handle"),
)
# Parts the restore leaves in the belief world that the gripper must not hold.
EXTRA_PARTS = ("rebot_printed_part",)


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
  parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
  parser.add_argument("--address", default="localhost:17080")
  parser.add_argument(
    "--config", default="configs/rebot/app_config_unload.yaml"
  )
  parser.add_argument("--outfeed_spot", type=int, default=0)
  parser.add_argument(
    "--skip_status",
    action="store_true",
    help="Do not ask the printer whether its print is done.",
  )
  parser.add_argument(
    "--wait_ready_min",
    type=float,
    default=60.0,
    help="How long the status step waits, door shut and arm outside, for a"
    " printer that is printing, cooling or lowering its bed (minutes; 0:"
    " stop at once when it is not ready). A blocked printer, an unknown job"
    " or three unanswered reads in a row stop the flow at once.",
  )
  parser.add_argument(
    "--printer",
    default=None,
    help="The PrusaLink service instance to ask for the status (default:"
    " 'prusalink' if deployed, else the registered printer with the door's"
    " marker id).",
  )
  parser.add_argument(
    "--skip_close", action="store_true", help="Leave the door open."
  )
  parser.add_argument(
    "--real_arm",
    action="store_true",
    help="Move the arm without measuring the world: the door is assumed"
    " where each step leaves it (set by the camera before closing), the"
    " checks against Gazebo are skipped. Needed on a real deployment; in"
    " simulation it rehearses that run (Gazebo is not read).",
  )
  parser.add_argument(
    "--test_door_drift_deg",
    type=float,
    default=None,
    help="Test aid, simulation only: just before the handle search, set the"
    " door to this angle (belief, then Gazebo reset from the belief world),"
    " as a real door may drift after opening. In (0, 180]; refused (exit 2)"
    " with --skip_close or a --stop_after before find_handle.",
  )
  parser.add_argument(
    "--stop_after",
    choices=[str(p) for p in flow.STOP_PHASES],
    default=None,
    help="Stop after this step (and its checks).",
  )
  return parser.parse_args(argv)


def placeholders(config: AppConfig) -> list[str]:
  """What the config does not settle yet; the tool refuses to run with any."""
  if config.unload is None:
    return ["the whole 'unload' section"]
  return list(config.unload.placeholders)


def _pose(pose3: Any) -> poses.Pose:
  """An SDK Pose3 as a plain pose."""
  t = [float(v) for v in pose3.translation]
  q = [float(v) for v in pose3.quaternion.xyzw]
  return ((t[0], t[1], t[2]), (q[0], q[1], q[2], q[3]))


def _proto_pose(pose: Any) -> poses.Pose:
  p, q = pose.position, pose.orientation
  return ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


class ClusterCell:
  """`unload_flow.Cell` on a deployed solution.

  With `assume_world` (always on a real arm) nothing is measured: `world()`
  is the belief world, the door where the last tree left it.
  """

  def __init__(
    self,
    solution: Any,
    config: AppConfig,
    printer: str | None = None,
    assume_world: bool = False,
  ) -> None:
    self._solution = solution
    self._assume_world = assume_world
    self._printer = printer
    # The finished print's job id from the last status read.
    self._finished_job: int | None = None
    self._config = config
    self._unload = explore_unload.unload_config(config)
    self._world = solution.world
    # One gripper for the door and the part, with the gripper section's own
    # widths (omts_app's adapter; the door section of this flow sets none).
    self._gripper = build_gripper(solution, config.gripper)
    door_cfg = config.door
    # The scan measured the printer: the door tree neither looks for the
    # marker nor moves to a look pose; it plans the pre-grasp from where the
    # scan left the arm (open_door, move_to_look=False).
    self._door_cfg = dataclasses.replace(door_cfg, detect=False)
    # Set by restore: the world's other top-level objects.
    self._others: list[str] = []

  # Running.

  def _robot(self) -> Robot:
    """Built for each tree, after the objects its exclusions name exist."""
    return Robot(
      solution=self._solution,
      config=self._config.robot,
      require_excluded_objects=True,
    )

  def _run(self, name: str, root: bt.Node, **kwargs: Any) -> None:
    try:
      run_operation(
        self._solution, bt.BehaviorTree(name=name, root=root), **kwargs
      )
    except OperationError as e:
      raise flow.OperationFailed(str(e), state=e.state) from e

  def shield(self) -> contextlib.AbstractContextManager[Callable[[], bool]]:
    return deferred_interrupts(
      "[!] Interrupt noted: the arm lets go of the handle first, then the"
      " flow stops."
    )

  def _result(self, skill: Any, key: str) -> Any:
    """The result a skill left on the last operation's blackboard."""
    value = self._solution.executive.operation.blackboard.get_value(key)
    if isinstance(value, any_pb2.Any):
      message = skill.info.create_result_message()
      if not value.Unpack(message):
        raise flow.OperationFailed(f"cannot read the result '{key}'")
      return message
    return value

  def sleep(self, seconds: float) -> None:
    time.sleep(seconds)

  # Operations.

  def restore(self) -> None:
    self._run(
      "Unload: restore",
      self._gripper.build_open_task(name="Open the gripper"),
      start_from_world_state=worlds.EditWorldId.INITIAL,
    )
    # The reset removed what an earlier run made: create every frame the trees
    # write (they can only move one).
    root = self._world.get_object("root")
    have = set(root.frame_names)
    for name in explore_unload.written_frames(self._config):
      if name not in have:
        self._world.create_frame(name, root)
    # What else stands in the world, for the outfeed's free-spot check.
    skip = {
      "root",
      flow.PRINTER,
      flow.GROUND,
      self._config.robot.arm_part_name,
      self._config.robot.tool_object_name,
      *(part.name for part in self._unload.parts),
    }
    self._others = [
      name
      for name in self.object_names()
      if name not in skip
      and str(self._world.get_object(name).parent_name) == "root"
    ]

  def scan(self) -> poses.Pose:
    self._run(
      "Unload: scan",
      explore_unload.build_scan_tree(
        self._solution, self._robot(), self._config
      ),
    )
    result = self._result(
      self._solution.skills.ai.omts.detect_aruco_markers,
      explore_unload.SCAN_RESULT,
    )
    return _proto_pose(result.root_t_printer)

  def spawn_printer(self, root_t_printer: poses.Pose) -> None:
    # Its frames were created by the restore (explore_unload.written_frames).
    self._run(
      "Unload: spawn the printer",
      explore_unload.build_spawn_printer_tree(
        self._solution, self._config, root_t_printer
      ),
    )

  def read_status(self) -> flow.PrinterStatus:
    skill = self._solution.skills.ai.omts.read_printer_status
    action = skill(
      printer=self._solution.resources[self._printer_instance()],
      _with_recommended_config=False,
    )
    self._run("Unload: printer status", bt.Task(action=action, name="Status"))
    result = self._solution.executive.operation.blackboard.get_value(
      action.result
    )
    printer = result.printer_status
    # Lowered only for a known job, and only for that one (lower_bed).
    self._finished_job = printer.job_id if printer.HasField("job_id") else None
    return flow.PrinterStatus(
      connected=bool(result.connected),
      ready_for_unload=bool(result.ready_for_unload),
      decision=type(result).Decision.Name(result.decision),
      bed_needs_lowering=bool(
        printer.print_finished
        and self._finished_job is not None
        and printer.HasField("unload_bed_z_mm")
        and not printer.bed_at_unload_height
      ),
    )

  def lower_bed(self) -> None:
    if self._finished_job is None:
      raise flow.OperationFailed("no finished job known: the bed stays")
    skill = self._solution.skills.ai.omts.lower_printer_bed
    action = skill(
      printer=self._solution.resources[self._printer_instance()],
      expected_job_id=self._finished_job,
      _with_recommended_config=False,
    )
    self._run("Unload: lower the bed", bt.Task(action=action, name="Bed"))

  def _printer_instance(self) -> str:
    """The printer service to ask: --printer, 'prusalink', or by marker id."""
    deployed = set(dir(self._solution.resources))
    if self._printer is not None:
      return self._printer
    if "prusalink" in deployed:
      return "prusalink"
    ids = {m.id for m in self._config.door.markers}
    try:
      refs = [p for p in load_printer_refs() if p.marker_id in ids]
    except PrinterProfileError as e:
      raise flow.OperationFailed(str(e)) from e
    found = [p.instance for p in refs if p.instance in deployed]
    if len(found) != 1:
      raise flow.OperationFailed(
        f"no single printer service for marker {sorted(ids)} (registered and"
        f" deployed: {found}); pass --printer=<instance> or --skip_status"
      )
    return found[0]

  def open_door(self) -> None:
    self._run(
      "Unload: open the door",
      build_open_door_tree(
        self._solution,
        self._robot(),
        self._gripper,
        self._door_cfg,
        tool_object_name=self._config.robot.tool_object_name,
        move_to_look=False,
      ),
    )

  def look_at_bed(self) -> flow.PartFound:
    skill = self._solution.skills.ai.omts.locate_known_part
    self._run(
      "Unload: look at the bed",
      explore_unload.build_look_at_bed_tree(
        self._solution, self._robot(), self._config
      ),
    )
    result = self._result(skill, explore_unload.PART_RESULT)
    return flow.PartFound(
      name=result.name,
      root_t_part=_proto_pose(result.root_t_object),
      score=result.score,
      margin=result.margin,
      coverage=result.coverage,
    )

  def spawn_part(self, part: UnloadPartConfig, pose: poses.Pose) -> None:
    self._run(
      "Unload: spawn the part",
      explore_unload.build_spawn_object_task(
        self._solution,
        asset_id=part.asset_id,
        object_name=explore_unload.PART_OBJECT,
        root_t_object=pose,
      ),
    )

  def pick(self, part: UnloadPartConfig, pose: poses.Pose, spot: int) -> None:
    self._run(
      "Unload: pick",
      explore_unload.build_pick_part_tree(
        self._solution,
        self._robot(),
        self._gripper,
        self._config,
        part,
        pose,
        self.printer_state().root_t_printer,
        spot_index=spot,
      ),
    )

  def place(self, part: UnloadPartConfig, spot: int) -> None:
    self._run(
      "Unload: place",
      build_release_to_outfeed_subtree(
        self._robot(),
        self._gripper,
        explore_unload.part_config(self._config, part),
        spot,
      ),
    )

  def find_handle(self) -> flow.HandleFound:
    skill = self._solution.skills.ai.omts.locate_door_handle
    self._run(
      "Unload: find the handle",
      explore_unload.build_find_handle_tree(
        self._solution, self._robot(), self._config
      ),
    )
    result = self._result(skill, explore_unload.HANDLE_RESULT)
    p = result.root_t_bar.position
    return flow.HandleFound(
      theta_deg=result.theta_deg, bar=(p.x, p.y, p.z), score=result.score
    )

  def _closing_door(self, start_deg: float) -> DoorConfig:
    """The door config of a closing arc from `start_deg`.

    Near 90 deg the tool points away from the low origin frame
    (unload.close_low_*), not from the radial origin.
    """
    if not self._unload.closing_uses_low_origin(start_deg):
      return self._door_cfg
    return dataclasses.replace(
      self._door_cfg,
      radial_origin_object_name=explore_unload.ROOT_OBJECT,
      radial_origin_frame_name=explore_unload.CLOSE_LOW_ORIGIN_FRAME,
    )

  def approach_handle(self, start_deg: float, layouts: list[int]) -> None:
    self._run(
      "Unload: approach the handle",
      open_door.build_approach_handle_tree(
        self._solution,
        self._robot(),
        self._gripper,
        self._closing_door(start_deg),
        start_deg=start_deg,
        release_deg=self._unload.close_release_deg,
        layouts=layouts,
      ),
    )

  def plan_guide(self, start_deg: float, waypoints: int) -> None:
    self._run(
      f"Unload: plan the closing arc ({waypoints} waypoints)",
      open_door.build_plan_guide_tree(
        self._robot(),
        self._closing_door(start_deg),
        start_deg=start_deg,
        release_deg=self._unload.close_release_deg,
        waypoints=waypoints,
        tool_object_name=self._config.robot.tool_object_name,
      ),
    )

  def guide_door(
    self, start_deg: float, held: bool, waypoints: int | None = None
  ) -> None:
    self._run(
      "Unload: guide the door",
      build_guide_door_tree(
        self._solution,
        self._robot(),
        self._gripper,
        self._closing_door(start_deg),
        start_deg=start_deg,
        release_deg=self._unload.close_release_deg,
        waypoints=waypoints,
        tool_object_name=self._config.robot.tool_object_name,
        held=held,
      ),
    )

  def leave_handle(self, measured_deg: float) -> None:
    self._run(
      "Unload: park without touching the door",
      open_door.build_leave_handle_tree(
        self._solution,
        self._robot(),
        self._door_cfg,
        measured_deg=measured_deg,
        park_joints=self._unload.start_joints,
        # Back the way find_handle came: the looks up to the one that covers
        # this angle (geometry: 100..180, then 90..100), in reverse.
        via_joints=list(
          reversed(
            self._unload.handle_look_joints[
              : 1 if measured_deg >= 100.0 else None
            ]
          )
        ),
      ),
    )

  def set_test_door(self, theta_deg: float) -> None:
    """Test aid (simulation only): the door drifts to `theta_deg`.

    The belief door is set (bar at rest), the spawned printer is anchored to
    the ground as in the deployed layout, and Gazebo is reset from the belief
    world. That reset also rebuilds every other object from the belief: the
    part on the outfeed becomes `unload_part` in Gazebo.
    """
    if not self._solution.is_simulated:
      raise flow.OperationFailed("--test_door_drift_deg needs a simulation")
    printer = self._world.get_kinematic_object(
      self._config.door.printer_object_name
    )
    names = list(printer.joint_entity_names)
    q = [float(v) for v in printer.joint_positions]
    q[names.index(self._config.door.hinge_joint_name)] = door.theta_to_q(
      theta_deg, q_lower=self._config.door.hinge_open_q
    )
    q[names.index(sync_door.CRANK_JOINT_NAME)] = door.HANDLE_BAR_REST_Q_RAD
    self._world.update_joint_positions(printer, q)
    if str(printer.parent_name) != flow.GROUND:
      self._world.reparent_object(printer, self._world.get_object(flow.GROUND))
    self._solution.simulator.reset()
    time.sleep(4.0)

  def release_door(self, measured_deg: float | None) -> None:
    self._run(
      "Unload: release the door",
      build_release_door_tree(
        self._solution,
        self._robot(),
        self._gripper,
        self._door_cfg,
        measured_deg=measured_deg,
        # Without a measured door it does not park (stale belief door).
        park_joints=self._unload.start_joints,
        tool_object_name=self._config.robot.tool_object_name,
      ),
      # Once started it ends: a further Ctrl-C must not leave the bar held.
      interruptible=False,
    )

  # Belief world.

  def arm_joints(self) -> tuple[float, ...]:
    arm = self._world.get_kinematic_object(self._config.robot.arm_part_name)
    return tuple(float(v) for v in arm.joint_positions)

  def object_names(self) -> list[str]:
    return [str(name) for name in self._world.list_object_names()]

  def object_pose(self, name: str) -> poses.Pose:
    return _pose(
      self._world.get_transform("root", self._world.get_object(name))
    )

  def held_objects(self) -> list[str]:
    holders = {
      self._config.robot.arm_part_name,
      self._config.robot.tool_object_name,
    }
    names = set(self.object_names())
    candidates = [
      *(part.name for part in self._unload.parts),
      *EXTRA_PARTS,
      explore_unload.PART_OBJECT,
    ]
    return [
      name
      for name in candidates
      if name in names
      and str(self._world.get_object(name).parent_name) in holders
    ]

  def printer_state(self) -> flow.PrinterState:
    door_cfg = self._config.door
    printer = self._world.get_kinematic_object(door_cfg.printer_object_name)
    names = list(printer.joint_entity_names)
    positions = [float(v) for v in printer.joint_positions]
    return flow.PrinterState(
      root_t_printer=self.object_pose(door_cfg.printer_object_name),
      parent=str(printer.parent_name),
      door_deg=door.q_to_theta(
        positions[names.index(door_cfg.hinge_joint_name)]
      ),
      crank_q=positions[names.index(sync_door.CRANK_JOINT_NAME)],
    )

  def delete_object(self, name: str) -> None:
    self._world.delete_object(self._world.get_object(name), force=True)

  def detach_part(self) -> None:
    name = explore_unload.PART_OBJECT
    if name not in self.object_names():
      return
    part = self._world.get_object(name)
    if str(part.parent_name) != "root":
      self._world.reparent_object(part, self._world.get_object("root"))

  def write_door(self, reading: flow.WorldReading) -> None:
    door_cfg = self._config.door
    if door_cfg.printer_object_name not in self.object_names():
      return
    printer = self._world.get_kinematic_object(door_cfg.printer_object_name)
    names = list(printer.joint_entity_names)
    positions = [float(v) for v in printer.joint_positions]
    positions[names.index(door_cfg.hinge_joint_name)] = door.theta_to_q(
      reading.door_deg, q_lower=door_cfg.hinge_open_q
    )
    positions[names.index(sync_door.CRANK_JOINT_NAME)] = reading.crank_q
    self._world.update_joint_positions(printer, positions)

  # The simulation.

  def world(self) -> flow.WorldReading | None:
    if self._assume_world:
      return self._assumed_world()
    state = sync_door.gazebo_state(q_lower=self._config.door.hinge_open_q)
    if state is None:
      return None
    return reading_from_state(
      state, [p.name for p in self._unload.parts], self._others
    )

  def _assumed_world(self) -> flow.WorldReading | None:
    """The belief world as the world; None without the printer in it."""
    if flow.PRINTER not in self.object_names():
      return None
    printer = self.printer_state()
    names = set(self.object_names())
    return flow.WorldReading(
      stamp_s=time.monotonic(),
      door_deg=printer.door_deg,
      crank_q=printer.crank_q,
      printer=printer.root_t_printer,
      parts={
        p.name: self.object_pose(p.name)
        for p in self._unload.parts
        if p.name in names
      },
      others={n: self.object_pose(n) for n in self._others if n in names},
      measured=False,
    )


def reading_from_state(
  state: sync_door.GazeboState,
  part_names: Sequence[str],
  other_names: Sequence[str] = (),
) -> flow.WorldReading | None:
  """The flow's view of a Gazebo pose message; None without the printer."""
  try:
    printer = state.in_world(flow.PRINTER, held_by=flow.GROUND)
  except KeyError:
    return None
  return flow.WorldReading(
    stamp_s=state.stamp_s,
    door_deg=state.door_deg,
    crank_q=state.crank_q,
    printer=printer,
    parts={n: state.models[n] for n in part_names if n in state.models},
    # Top-level objects only: Gazebo gives nested links relative to their
    # model, so not every name in the message is in the world frame.
    others={n: state.models[n] for n in other_names if n in state.models},
  )


def refusal(solution: Any, real_arm: bool = False) -> tuple[int, str] | None:
  """Why the flow must not start on this deployment, or None."""
  if not solution.is_simulated and not real_arm:
    return (
      flow.EXIT_REFUSED,
      "not a simulated deployment: pass --real_arm to move the real arm (the"
      " door and the part are then assumed from the belief world, not"
      " measured).",
    )
  executive = solution.executive
  if executive.has_operation and not executive.operation.done:
    return (
      flow.EXIT_REFUSED,
      "the executive is running (or holds a suspended) operation; stop it"
      " first.",
    )
  missing = [
    f"ai.{package}.{name}"
    for package, name in REQUIRED_SKILLS
    if not hasattr(getattr(solution.skills.ai, package), name)
  ]
  if missing:
    return (flow.EXIT_SETUP_FAILED, f"skills not deployed: {missing}")
  return None


def main(argv: Sequence[str] | None = None) -> int:
  args = parse_args(argv)
  try:
    config = load_app_config(args.config)
    unload = explore_unload.unload_config(config)
  except (KeyError, ValueError, OSError) as e:
    print(f"[!] Setup failed, nothing ran: {type(e).__name__}: {e}")
    return flow.EXIT_SETUP_FAILED
  drift = args.test_door_drift_deg
  if drift is not None and not 0.0 < drift <= 180.0:  # False for NaN
    print(f"[!] --test_door_drift_deg must be in (0, 180], got {drift}")
    return flow.EXIT_BAD_ARGS
  if drift is not None and args.real_arm:
    print("[!] --test_door_drift_deg is a simulation aid, not for --real_arm")
    return flow.EXIT_BAD_ARGS
  options = flow.Options(
    spot=args.outfeed_spot,
    skip_status=args.skip_status,
    skip_close=args.skip_close,
    wait_ready_s=args.wait_ready_min * 60.0,
    stop_after=None if args.stop_after is None else flow.Phase(args.stop_after),
    test_door_drift_deg=args.test_door_drift_deg,
  )
  bad = flow.spot_count_error(unload, args.outfeed_spot) or flow.options_error(
    options
  )
  if bad is not None:
    print(f"[!] {bad}")
    return flow.EXIT_BAD_ARGS
  pending = placeholders(config)
  if pending:
    print(
      f"[!] Not running: {args.config} still has placeholders: {pending}"
      " (see the comments there)."
    )
    return flow.EXIT_PLACEHOLDERS
  # A run started from a background shell inherits "ignore SIGINT", and a
  # `kill` sends SIGTERM: both must stop the flow as Ctrl-C does.
  signal.signal(signal.SIGINT, signal.default_int_handler)
  signal.signal(signal.SIGTERM, signal.default_int_handler)
  try:
    solution = deployments.connect(address=args.address)
    refused = refusal(solution, args.real_arm)
    if refused is not None:
      print(f"[!] Not running: {refused[1]}")
      return refused[0]
    real = not solution.is_simulated
    if args.real_arm:
      print(
        "[!] Real-arm mode: the door and the part are assumed, not measured."
        + ("" if real else " (Rehearsed in simulation: Gazebo is not read.)")
      )
    cell = ClusterCell(
      solution, config, printer=args.printer, assume_world=args.real_arm
    )
  except KeyboardInterrupt:
    return flow.EXIT_INTERRUPTED
  except Exception as e:
    print(f"[!] Setup failed, nothing ran: {type(e).__name__}: {e}")
    return flow.EXIT_SETUP_FAILED
  return flow.run(cell, unload, options, say=lambda s: print(s, flush=True))


if __name__ == "__main__":
  sys.exit(main())
