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

"""Opens the printer's door: one behavior tree made of installed skills.

The tree, in order (skill ids in brackets):

  1. Open the gripper [ai.intrinsic.control_pinch_gripper], so a handle left
     held by an earlier failed run is let go before the arm moves.
  2. Look at the marker and locate the printer, one look pose after the
     other (`door.look_joints`, then `door.look_joints_fallbacks` in order)
     until one succeeds: a joint move to the pose [ai.intrinsic.move_robot],
     fully collision checked; detect the marker(s)
     [ai.omts.detect_aruco_markers]; write the measured `root_t_printer`,
     read from the blackboard, as the printer's pose
     [ai.intrinsic.update_world]. A failed look move, a marker not found or
     ambiguous, or a view the detector rejects hands over to the next pose;
     the write comes last, so a failed try writes nothing. When no pose
     locates the printer the tree fails here, before any approach. With
     `door.detect` False there is only the move to `door.look_joints`,
     or no move at all with `move_to_look=False` (`unload_printer`).
     The look moves are fully checked against the belief world: an arm left
     touching the handle fails them, but only if the belief door matches the
     real one (see "After a cancelled run" below).
  4. Generate the arc frames about the hinge [ai.omts.generate_arc_frames]:
     <prefix>_pregrasp, <prefix>_grasp, <prefix>_wp_00..wp_(N-1) and
     <prefix>_retreat, as root-frame tool poses. Every pose in the tree comes
     from these frames; the tree computes none itself.
  5. Move to <prefix>_pregrasp (ANY, fully checked) and <prefix>_grasp
     (LINEAR), close on the handle.
  6. Swing the door: blended JOINT moves through the first M waypoints, the
     full arc first, then the shorter fallbacks, longest first. The swings are
     the branches of one Selector, each with a condition that plans it
     [ai.intrinsic.preplan_motion, which moves nothing]: the first swing whose
     preplan succeeds runs, and its outcome is final; only a swing whose
     preplan fails hands over to the next one, while the arm is still at the
     grasp. The preplan is a close proxy,
     not an exact test, of whether move_robot can plan the swing (see
     `Robot.build_preplan_task`): it also fails for other errors (the
     planner unreachable, say), which then read as "cannot be planned". Once
     the preplan passed, the swing runs; if move_robot fails (its own plan,
     or while executing, when the arm may stop anywhere on the arc), the
     handle is released, the arm backs off and the tree fails; no other
     swing is tried, as it would start again at <prefix>_wp_00 with the door
     possibly partly open. After a swing, an update_world sets the belief
     door joint to the angle it reached (best effort), so later planning
     sees the open door. When no swing's preplan passes, the handle is
     released, the arm backs off and the tree fails.
  7. Release the handle and back off by `door.approach_offset_m` along the
     tool's -Z [ai.intrinsic.move_robot, relative].

NEVER PRESS, NEVER LIFT (the handle's limits, src/core/door.py): the arm
never presses the closed door (on the real door a push loads the pane's edge
and the stock handle's flange), never touches the door again once it has let
go of it, and never lifts the bar upward (the printed rail is held down only by
its weight and friction and would slide up off the strip). The opening tree
keeps to that: its arc is always an opening one (`total_angle_deg = -target_deg`, the bar moving out, away from the
printer; tests/unit/test_door_model.py) about the vertical hinge axis, so the
grip point keeps its height; with `door.pitch_deg` 0 the grasp and every
back-off are level, the grasp approaches with the gripper open and stops with
the bar between the fingers, and every back-off goes along the tool's -Z,
away from the bar. This tree never closes the door: that is done by hand, or in
simulation with `control_door --action=close` (a belief-world write) or a
simulation reset. The simulation cannot show a push's or a lift's damage, so
keep the rule when changing the trees.

Closing (`build_guide_door_tree`, then `build_release_door_tree`; only
`tools/printer/unload_printer` runs them, in simulation): the gripper guides
the held bar back along the same arc, level, from the door's MEASURED angle to
a few degrees before closed, and lets go there; the hinges pull the door shut
over the rest. The arm never carries the door to 0 and never follows it.
`handle_grip` is read at the belief door's angle, so the belief door must hold
the measured angle before that tree starts.

Besides the skill calls, the pinch gripper adapter adds a short dwell (a
PythonScript sleep) after each gripper command.

Only the moves that touch the handle (grasp, swings, back-offs) exclude the
gripper<->handle contact from collision checking. The pre-grasp keeps full
checking: there the open gripper's fingertips stop
`approach_offset_m - grip_depth_m` (45 mm) short of the bar's axis, and the bar
reaches at most 21.5 mm from it.

Retreat: the arm ends at the last waypoint of whichever swing ran, and every
waypoint's retreat is that waypoint backed off along the tool's approach axis
(the skill's <prefix>_retreat is exactly that for the full arc). A relative
move along tool -Z therefore reaches the right retreat pose for every
alternative without generating more frames or choosing a frame at run time.

The door is assumed closed when the tree starts (as `grip_frame_name` must be
read at the start of the arc, and the belief door angles written are absolute).

After a cancelled run: cancelling the executive runs none of the tree's
release or back-off steps. After a cancel mid-swing the gripper can still be
closed on a partly open door while the belief door is still closed; the next
run would open the gripper and plan its look move against the closed belief
door, so it could sweep through the real handle or pane. Before running the
tree again, either
  - in simulation, bring the belief door to the real one with
    `bazel run //tools/printer:sync_door -- --duration=5` (reads Gazebo's door
    and writes the belief door joint; needs the GZ_* environment set up as
    in tools/printer/demo_open_door.sh), check it with
    `bazel run //tools/printer:control_door` (status), then release the
    handle with `bazel run //tools/gripper:control_gripper --
    --gripper_type=pinch --action=open` and jog the arm clear of the door
    (tools/jogging) before closing it (`control_door --action=close` in
    simulation); or
  - on a real printer (no door sensor), release the gripper and move the arm
    clear by hand or with the jogging tools, and close the door by hand, so
    the real door matches the closed belief door the tree assumes.
"""

import dataclasses
import math
from collections.abc import Sequence
from typing import Any

from intrinsic.icon.proto import joint_space_pb2
from intrinsic.math.proto import point_pb2, pose_pb2, quaternion_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.world.proto import (
  object_world_refs_pb2,
  object_world_updates_pb2,
)

from src.behaviors.motions import (
  create_move_to_frame_task,
  create_relative_retract_task,
)
from src.core.config import DoorConfig, DoorMarkerConfig
from src.hardware.gripper import GripperInterface
from src.hardware.robot import Robot
from src.utils.math_utils import create_transform_node_ref
from src.utils.script_utils import create_dwell_task

# The arc frames are children of the root object.
ROOT_OBJECT = "root"
# The closing arc's frames, apart from the opening arc's.
CLOSE_FRAME_PREFIX = "door_close"
CLOSE_MAX_STEP_DEG = 2.5


@dataclasses.dataclass(frozen=True)
class SwingAlternative:
  """One door swing: through the first `num_waypoints` arc waypoints.

  Attributes:
      num_waypoints: How many waypoints of the full arc the swing goes through.
      angle_deg: The door angle at its last waypoint, degrees.
  """

  num_waypoints: int
  angle_deg: float


def pregrasp_frame_name(prefix: str) -> str:
  """generate_arc_frames' pre-grasp frame (start angle, backed off)."""
  return f"{prefix}_pregrasp"


def grasp_frame_name(prefix: str) -> str:
  """generate_arc_frames' grasp frame (start angle)."""
  return f"{prefix}_grasp"


def waypoint_frame_name(prefix: str, index: int) -> str:
  """generate_arc_frames' waypoint frame `index` (0-based, 2 digits)."""
  return f"{prefix}_wp_{index:02d}"


def swing_alternatives(door_cfg: DoorConfig) -> list[SwingAlternative]:
  """The swings to try, longest first: the full arc, then the fallbacks.

  The fallbacks are sorted longest first whatever their configured order. A
  fallback angle snaps to the nearest waypoint of the full arc (at least the
  first). Angles at or beyond the target, and repeats, are skipped.
  """
  n = door_cfg.num_waypoints
  target = door_cfg.target_deg
  counts = [n]
  for angle in door_cfg.fallback_deg:
    if angle >= target:
      continue
    m = min(n, max(1, round(angle * n / target)))
    if m not in counts:
      counts.append(m)
  return [
    SwingAlternative(num_waypoints=m, angle_deg=target * m / n)
    for m in sorted(counts, reverse=True)
  ]


def hinge_position(door_cfg: DoorConfig, angle_deg: float) -> float:
  """The door joint's position (rad) with the door open by `angle_deg`.

  DoorConfig keeps `radians(target_deg)` within `hinge_closed_q`; the clamp
  only absorbs its rounding tolerance.
  """
  return max(0.0, door_cfg.hinge_closed_q - math.radians(angle_deg))


def _contact_pairs(
  door_cfg: DoorConfig, tool_object_name: str
) -> list[tuple[str, str]]:
  """The gripper may touch the handle it holds, nothing else."""
  handle = f"{door_cfg.printer_object_name}/{door_cfg.handle_entity_name}"
  return [(tool_object_name, handle)]


def _marker_pose(marker: DoorMarkerConfig) -> pose_pb2.Pose:
  x, y, z = marker.position
  qx, qy, qz, qw = marker.quaternion
  return pose_pb2.Pose(
    position=point_pb2.Point(x=x, y=y, z=z),
    orientation=quaternion_pb2.Quaternion(x=qx, y=qy, z=qz, w=qw),
  )


def build_locate_printer_subtree(
  solution: Any, door_cfg: DoorConfig, *, name_suffix: str = ""
) -> bt.Node:
  """Detects the printer's marker(s) and writes the measured printer pose.

  The detection's `root_t_printer` goes to update_world through the
  blackboard, in the same tree. The write runs only after a successful
  detection and is one world update, so a failed attempt leaves the
  printer's pose as it was.
  """
  skills = solution.skills.ai
  detect = skills.omts.detect_aruco_markers(
    camera=solution.resources[door_cfg.camera_name],
    rgb_sensor=door_cfg.rgb_sensor,
    marker_ids=[marker.id for marker in door_cfg.markers],
    marker_size_m=door_cfg.marker_size_m,
    printer_t_marker=[_marker_pose(marker) for marker in door_cfg.markers],
  )
  update_world = skills.intrinsic.update_world
  world_ns = update_world.intrinsic_proto.world
  printer = create_transform_node_ref(door_cfg.printer_object_name)
  write_pose = update_world(
    update=world_ns.ObjectWorldUpdate(
      update_transform=world_ns.UpdateTransformRequest(
        node_a=create_transform_node_ref(ROOT_OBJECT),
        node_b=printer,
        node_to_update=printer,
        a_t_b=detect.result.root_t_printer,
      )
    )
  )
  return bt.Sequence(
    name=f"Door: locate the printer{name_suffix}",
    children=[
      bt.Task(
        action=detect, name=f"Door: detect the printer's marker{name_suffix}"
      ),
      bt.Task(
        action=write_pose,
        name=f"Door: write the measured printer pose{name_suffix}",
      ),
    ],
  )


def look_poses(door_cfg: DoorConfig) -> list[tuple[float, ...]]:
  """The look poses in the order they are tried: look_joints, fallbacks."""
  return [door_cfg.look_joints, *door_cfg.look_joints_fallbacks]


def _look_pose_label(index: int) -> str:
  return (
    "door.look_joints"
    if index == 0
    else f"door.look_joints_fallbacks[{index - 1}]"
  )


def build_look_and_locate_subtree(
  solution: Any, robot: Robot, door_cfg: DoorConfig
) -> bt.Node:
  """Looks at the marker from each look pose in turn until it is located.

  Each try is one Sequence: the look move, the detection, the pose write.
  Any failure in a try (the move, no or an ambiguous marker, a view the
  detector rejects) hands over to the next look pose; the write is the last
  step, so a failed try writes nothing. When every pose fails, the tree
  fails here, with the gripper open and before any approach to the door.
  """
  poses = look_poses(door_cfg)
  tries: list[bt.Node] = []
  for index, pose in enumerate(poses):
    # One pose keeps the names of a single look.
    suffix = "" if len(poses) == 1 else f" (pose {index + 1}/{len(poses)})"
    tries.append(
      bt.Sequence(
        name=f"Door: look and locate{suffix}",
        children=[
          robot.build_move_joint_task(
            joint_space_pb2.JointVec(joints=list(pose)),
            name=f"Door: look at the marker{suffix}",
          ),
          build_locate_printer_subtree(solution, door_cfg, name_suffix=suffix),
        ],
      )
    )
  tried = ", ".join(_look_pose_label(i) for i in range(len(poses)))
  tries.append(
    bt.Fail(
      failure_message=(
        f"The printer's marker was not located from any look pose ({tried});"
        " the arm did not approach the door"
      ),
      name="Door: printer not located",
    )
  )
  return bt.Fallback(
    name="Door: look at the marker and locate the printer", children=tries
  )


def build_generate_arc_frames_task(
  solution: Any,
  door_cfg: DoorConfig,
  *,
  closing_deg: float | None = None,
) -> bt.Node:
  """Writes the pre-grasp, grasp, waypoint and retreat frames of the arc.

  Opening the door by theta is a rotation of -theta about the hinge's +z. With
  `closing_deg` the arc turns the other way by that much, from the belief
  door's current angle, under `CLOSE_FRAME_PREFIX`.
  """
  if closing_deg is None:
    total, count = -door_cfg.target_deg, door_cfg.num_waypoints
    prefix = door_cfg.frame_prefix
  else:
    total, count = closing_deg, closing_waypoints(closing_deg)
    prefix = CLOSE_FRAME_PREFIX
  arc_skill = solution.skills.ai.omts.generate_arc_frames
  orientation_cls = arc_skill.omts.motion.ToolOrientation
  orientation = orientation_cls(
    mode=getattr(orientation_cls.Mode, door_cfg.orientation_mode),
    azimuth_deg=door_cfg.azimuth_deg,
    pitch_deg=door_cfg.pitch_deg,
  )
  printer = door_cfg.printer_object_name
  action = arc_skill(
    pivot_frame=create_transform_node_ref(printer, door_cfg.hinge_frame_name),
    grip_frame=create_transform_node_ref(printer, door_cfg.grip_frame_name),
    radial_origin_frame=create_transform_node_ref(
      door_cfg.radial_origin_object_name, door_cfg.radial_origin_frame_name
    ),
    total_angle_deg=total,
    num_waypoints=count,
    orientation=orientation,
    grip_depth_m=door_cfg.grip_depth_m,
    approach_offset_m=door_cfg.approach_offset_m,
    frame_prefix=prefix,
  )
  return bt.Task(
    action=action,
    name=(
      f"Door: generate the arc frames ({abs(total):g} deg, {count} waypoints)"
    ),
  )


def closing_waypoints(closing_deg: float) -> int:
  """Waypoints of a closing arc: steps of at most CLOSE_MAX_STEP_DEG."""
  return max(1, math.ceil(closing_deg / CLOSE_MAX_STEP_DEG - 1e-9))


def build_set_belief_door_task(
  solution: Any, door_cfg: DoorConfig, angle_deg: float
) -> bt.Node:
  """Sets the belief door joint (only it) to `angle_deg` open."""
  update = object_world_updates_pb2.ObjectWorldUpdate(
    update_object_joint=object_world_updates_pb2.UpdateObjectJointRequest(
      object=object_world_refs_pb2.ObjectReference(
        by_name=object_world_refs_pb2.ObjectReferenceByName(
          object_name=door_cfg.printer_object_name
        )
      ),
      joint_name=door_cfg.hinge_joint_name,
      joint_position=hinge_position(door_cfg, angle_deg),
    )
  )
  return bt.Task(
    action=solution.skills.ai.intrinsic.update_world(update=update),
    name=f"Door: belief door at {angle_deg:.0f} deg",
  )


def _give_up(
  robot: Robot,
  gripper: GripperInterface,
  door_cfg: DoorConfig,
  contact: Sequence[tuple[str, str]],
  why: str,
  message: str,
) -> bt.Node:
  """Releases the handle, backs off along tool -Z and fails the tree."""
  return bt.Sequence(
    name=f"Door: {why}",
    children=[
      gripper.build_open_task(name=f"Door: release the handle ({why})"),
      create_relative_retract_task(
        robot,
        door_cfg.approach_offset_m,
        excluded_collision_pairs=contact,
        task_name=f"Door: back off the handle ({why})",
      ),
      bt.Fail(failure_message=message, name=f"Door: not opened ({why})"),
    ],
  )


def build_swing_subtree(
  solution: Any,
  robot: Robot,
  gripper: GripperInterface,
  door_cfg: DoorConfig,
  contact: Sequence[tuple[str, str]],
) -> bt.Node:
  """The swings, longest first, as the branches of one Selector.

  Swing k runs only when its condition, a preplan of exactly its motion's
  parameters, succeeds; otherwise the next shorter swing is considered. A
  preplan moves nothing, so a shorter swing only ever starts with the arm at
  the grasp. Once a swing runs, its outcome is final: if move_robot fails
  (its own plan, which the preplan does not guarantee, or while executing),
  the handle is released, the arm backs off and the tree fails.
  The last branch has no condition: it gives up. (A Fallback would not do: it
  moves to its next child after any failure, also one in the middle of the
  motion.)
  """
  prefix = door_cfg.frame_prefix
  branches: list[bt.Selector.Branch] = []
  for alternative in swing_alternatives(door_cfg):
    frames = [
      (ROOT_OBJECT, waypoint_frame_name(prefix, i))
      for i in range(alternative.num_waypoints)
    ]
    label = f"{alternative.angle_deg:.0f} deg"
    swing = robot.build_move_blended_cartesian_task(
      frames,
      motion_type="JOINT",
      excluded_collision_pairs=contact,
      name=(
        f"Door: swing to {label} ({alternative.num_waypoints} waypoints, JOINT)"
      ),
      joint_tightness_rad=door_cfg.joint_tightness_rad,
    )
    plan = robot.build_preplan_task(
      swing, name=f"Door: plan the swing to {label}"
    )
    run = bt.Fallback(
      name=f"Door: swing to {label}",
      children=[
        bt.Sequence(
          name=f"Door: swing to {label} and record it",
          children=[
            swing,
            # Best effort: a failed belief write is not a failed swing.
            bt.Fallback(
              name=f"Door: record the door at {label} (best effort)",
              children=[
                build_set_belief_door_task(
                  solution, door_cfg, alternative.angle_deg
                ),
                bt.Sequence(name="Door: belief door not updated", children=[]),
              ],
            ),
          ],
        ),
        _give_up(
          robot,
          gripper,
          door_cfg,
          contact,
          f"swing to {label} failed",
          f"The swing to {label} passed its preplan but move_robot failed"
          " (its own plan or while executing); the door may be partly open"
          " and the belief door is not updated",
        ),
      ],
    )
    branches.append(
      bt.Selector.Branch(condition=bt.SubTreeCondition(plan), node=run)
    )
  # An explicit always-true condition: the proto does not say that a Selector
  # branch without one is taken (a Fallback try's is; this one's is not).
  branches.append(
    bt.Selector.Branch(
      condition=always_true(),
      node=_give_up(
        robot,
        gripper,
        door_cfg,
        contact,
        "no swing plannable",
        "No door swing could be planned",
      ),
    )
  )
  return bt.Selector(
    name="Door: the longest swing that can be planned", branches=branches
  )


def build_open_door_tree(
  solution: Any,
  robot: Robot,
  gripper: GripperInterface,
  door_cfg: DoorConfig,
  *,
  tool_object_name: str = "gripper",
  move_to_look: bool = True,
  name: str = "Open the printer door",
) -> bt.Node:
  """Builds the door-opening tree (see the module docstring).

  Args:
      solution: Connected SBL solution (its skills and resources).
      robot: Robot adapter of the arm.
      gripper: Gripper adapter.
      door_cfg: The door section of the cell configuration.
      tool_object_name: World object of the gripper; only its contact with the
        handle is excluded from collision checking.
      move_to_look: With `door_cfg.detect` False, whether to move to
        `door_cfg.look_joints` first. False: the pre-grasp is planned from
        wherever the arm is (the caller has already measured the printer).
      name: Name of the returned Sequence.

  Returns:
      A Sequence node; wrap it in `bt.BehaviorTree` to run it.
  """
  contact = _contact_pairs(door_cfg, tool_object_name)
  prefix = door_cfg.frame_prefix
  children: list[bt.Node] = [
    gripper.build_open_task(name="Door: open the gripper"),
  ]
  if door_cfg.detect:
    children.append(build_look_and_locate_subtree(solution, robot, door_cfg))
  elif move_to_look:
    # Nothing to locate: one look move (a known start for the pre-grasp).
    children.append(
      robot.build_move_joint_task(
        joint_space_pb2.JointVec(joints=list(door_cfg.look_joints)),
        name="Door: look at the marker",
      )
    )
  children += [
    build_generate_arc_frames_task(solution, door_cfg),
    create_move_to_frame_task(
      robot,
      pregrasp_frame_name(prefix),
      ROOT_OBJECT,
      motion_type="ANY",
      task_name="Door: move to the pre-grasp (ANY)",
    ),
    create_move_to_frame_task(
      robot,
      grasp_frame_name(prefix),
      ROOT_OBJECT,
      motion_type="LINEAR",
      excluded_collision_pairs=contact,
      task_name="Door: move to the grasp (LINEAR)",
    ),
    gripper.build_close_task(name="Door: close on the handle"),
    build_swing_subtree(solution, robot, gripper, door_cfg, contact),
    gripper.build_open_task(name="Door: release the handle"),
    create_relative_retract_task(
      robot,
      door_cfg.approach_offset_m,
      excluded_collision_pairs=contact,
      task_name=(
        f"Door: retreat {door_cfg.approach_offset_m * 100:.1f} cm (-Z tool)"
      ),
    ),
  ]
  return bt.Sequence(name=name, children=children)


def closing_prefix(waypoints: int) -> str:
  """The frame prefix of a closing arc of `waypoints` waypoints."""
  return f"{CLOSE_FRAME_PREFIX}_n{waypoints}"


def _check_closing(start_deg: float, release_deg: float) -> None:
  if not 0.0 < release_deg < start_deg <= 180.0:  # False for NaN
    raise ValueError(
      "closing needs 0 < release_deg < start_deg <= 180, got start"
      f" {start_deg} and release {release_deg}"
    )


def _closing_arc_task(
  solution: Any, door_cfg: DoorConfig, closing_deg: float, waypoints: int
) -> bt.Node:
  """build_generate_arc_frames_task for one closing layout."""
  arc_skill = solution.skills.ai.omts.generate_arc_frames
  orientation_cls = arc_skill.omts.motion.ToolOrientation
  printer = door_cfg.printer_object_name
  action = arc_skill(
    pivot_frame=create_transform_node_ref(printer, door_cfg.hinge_frame_name),
    grip_frame=create_transform_node_ref(printer, door_cfg.grip_frame_name),
    radial_origin_frame=create_transform_node_ref(
      door_cfg.radial_origin_object_name, door_cfg.radial_origin_frame_name
    ),
    total_angle_deg=closing_deg,
    num_waypoints=waypoints,
    orientation=orientation_cls(
      mode=getattr(orientation_cls.Mode, door_cfg.orientation_mode),
      azimuth_deg=door_cfg.azimuth_deg,
      pitch_deg=door_cfg.pitch_deg,
    ),
    grip_depth_m=door_cfg.grip_depth_m,
    approach_offset_m=door_cfg.approach_offset_m,
    frame_prefix=closing_prefix(waypoints),
  )
  return bt.Task(
    action=action,
    name=(
      f"Door: generate the closing arc ({closing_deg:g} deg,"
      f" {waypoints} waypoints)"
    ),
  )


def _closing_swing(
  robot: Robot,
  door_cfg: DoorConfig,
  contact: Sequence[tuple[str, str]],
  label: str,
  waypoints: int,
) -> bt.Node:
  prefix = closing_prefix(waypoints)
  return robot.build_move_blended_cartesian_task(
    [(ROOT_OBJECT, waypoint_frame_name(prefix, i)) for i in range(waypoints)],
    motion_type="JOINT",
    excluded_collision_pairs=contact,
    name=f"Door: guide from {label} ({waypoints} waypoints, JOINT)",
    joint_tightness_rad=door_cfg.joint_tightness_rad,
  )


def _guide_moves(
  robot: Robot,
  door_cfg: DoorConfig,
  contact: Sequence[tuple[str, str]],
  label: str,
  waypoints: int,
) -> tuple[bt.Node, bt.Node]:
  """The guide's two motions, as it runs them and as they are planned.

  The grasp (LINEAR, from the pre-grasp) and the arc (blended JOINT, from the
  grasp). One builder for both trees: the plan is of exactly the calls that
  run.
  """
  grasp = create_move_to_frame_task(
    robot,
    grasp_frame_name(closing_prefix(waypoints)),
    ROOT_OBJECT,
    motion_type="LINEAR",
    excluded_collision_pairs=contact,
    task_name="Door: move to the handle (LINEAR)",
  )
  return grasp, _closing_swing(robot, door_cfg, contact, label, waypoints)


def build_approach_handle_tree(
  solution: Any,
  robot: Robot,
  gripper: GripperInterface,
  door_cfg: DoorConfig,
  *,
  start_deg: float,
  release_deg: float,
  layouts: Sequence[int],
) -> bt.Node:
  """Opens the gripper, writes the closing arcs, goes to the pre-grasp.

  Touches nothing: the pre-grasp is `approach_offset_m` off the bar and the
  move to it has no collision exclusion. The belief door must stand at
  `start_deg`, the measured angle: the arcs are generated from the handle's
  belief pose. One arc per layout (its number of waypoints), each under its
  own prefix; they share the pre-grasp and the grasp.
  """
  _check_closing(start_deg, release_deg)
  if not layouts:
    raise ValueError("at least one closing layout is needed")
  closing = start_deg - release_deg
  return bt.Sequence(
    name=f"Approach the handle at {start_deg:.1f} deg",
    children=[
      gripper.build_open_task(name="Door: open the gripper"),
      *(_closing_arc_task(solution, door_cfg, closing, n) for n in layouts),
      create_move_to_frame_task(
        robot,
        pregrasp_frame_name(closing_prefix(layouts[0])),
        ROOT_OBJECT,
        motion_type="ANY",
        task_name="Door: move to the handle's pre-grasp (ANY)",
      ),
    ],
  )


def build_plan_guide_tree(
  robot: Robot,
  door_cfg: DoorConfig,
  *,
  start_deg: float,
  release_deg: float,
  waypoints: int,
  tool_object_name: str = "gripper",
) -> bt.Node:
  """Plans (moves nothing) the guide's grasp and arc of one layout.

  Exactly the two move_robot calls `build_guide_door_tree` runs, with the
  same parameters, planned in order: the arc from where the grasp ends. The
  plan sees the gripper as it is at the pre-grasp (open); the arc runs with
  it closed on the bar.
  """
  _check_closing(start_deg, release_deg)
  contact = _contact_pairs(door_cfg, tool_object_name)
  label = f"{start_deg:.1f} to {release_deg:.1f} deg"
  grasp, arc = _guide_moves(robot, door_cfg, contact, label, waypoints)
  return robot.build_preplan_task(
    [grasp, arc],
    name=f"Door: plan the grasp and the arc from {label} ({waypoints} wp)",
  )


def build_guide_door_tree(
  solution: Any,
  robot: Robot,
  gripper: GripperInterface,
  door_cfg: DoorConfig,
  *,
  start_deg: float,
  release_deg: float,
  waypoints: int | None = None,
  tool_object_name: str = "gripper",
  held: bool = False,
) -> bt.Node:
  """Takes the handle and guides the door to `release_deg`, still held.

  Not held: the arm is at the pre-grasp of `build_approach_handle_tree`, and
  `build_plan_guide_tree` planned this layout's two motions there; nothing was
  touched before. This tree grasps (LINEAR), closes and swings in one JOINT
  motion, with no shorter alternative: a door left half way is worse than one
  left open. It ends, also when it fails after the grasp, with the gripper closed
  on the bar: `build_release_door_tree` must follow.

  Held (the one corrective step): the bar is in the gripper at `start_deg`;
  the arc is generated from there and continued.

  Args:
      solution: Connected SBL solution (its skills and resources).
      robot: Robot adapter of the arm. The printer must be in the belief world
        when this is called, so the handle's exclusion resolves.
      gripper: Gripper adapter.
      door_cfg: The door section of the cell configuration.
      start_deg: The measured door angle.
      release_deg: The door angle to stop at, above 0.
      waypoints: The layout that was planned (not held); held: None, the
        fewest waypoints of at most CLOSE_MAX_STEP_DEG.
      tool_object_name: World object of the gripper.
      held: The bar is already in the gripper at `start_deg`.

  Raises:
      ValueError: The angles are not 0 < release < start <= 180, or no layout
        is given when not held.
  """
  _check_closing(start_deg, release_deg)
  closing = start_deg - release_deg
  contact = _contact_pairs(door_cfg, tool_object_name)
  label = f"{start_deg:.1f} to {release_deg:.1f} deg"
  if held:
    n = waypoints or closing_waypoints(closing)
    return bt.Sequence(
      name=f"Guide the held door from {label}",
      children=[
        _closing_arc_task(solution, door_cfg, closing, n),
        _closing_swing(robot, door_cfg, contact, label, n),
      ],
    )
  if waypoints is None:
    raise ValueError("a planned layout (waypoints) is needed to grasp")
  grasp, arc = _guide_moves(robot, door_cfg, contact, label, waypoints)
  return bt.Sequence(
    name=f"Guide the door from {label}",
    children=[
      grasp,
      gripper.build_close_task(name="Door: close on the handle"),
      arc,
    ],
  )


def build_leave_handle_tree(
  solution: Any,
  robot: Robot,
  door_cfg: DoorConfig,
  *,
  measured_deg: float,
  park_joints: Sequence[float],
  via_joints: Sequence[Sequence[float]] = (),
) -> bt.Node:
  """After a guide that never grasped: record the door and park, no back-off.

  The gripper never closed on the bar, so there is nothing to let go of. The
  park is planned around the measured door like any other move, through
  `via_joints` (the handle looks the arm came by, in reverse): a straight joint
  path from the pre-grasp to the start is not always plannable (door at 90
  deg). If the park fails, the tree still succeeds: the caller reads the
  arm's joints to tell where it stopped (at the last look pose, which is clear
  of the door at any angle from 90 to 180 deg, when the park was not
  plannable).
  """
  return bt.Sequence(
    name="Leave the untouched handle and park",
    children=[
      bt.Fallback(
        name="Door: record the measured angle (best effort)",
        children=[
          build_set_belief_door_task(solution, door_cfg, measured_deg),
          bt.Sequence(name="Door: belief door not updated", children=[]),
        ],
      ),
      *(
        robot.build_move_joint_task(
          joint_space_pb2.JointVec(joints=list(joints)),
          name=f"Back by handle look {i + 1}",
        )
        for i, joints in enumerate(via_joints)
      ),
      bt.Fallback(
        name="Park, else stay at the handle look",
        children=[
          robot.build_move_joint_task(
            joint_space_pb2.JointVec(joints=list(park_joints)),
            name="Park the arm",
          ),
          bt.Sequence(name="No park planned: stay at the look", children=[]),
        ],
      ),
    ],
  )


ALWAYS_TRUE_CEL = "true"


def always_true() -> bt.Condition:
  """A condition that always holds: the CEL literal `true`."""
  return bt.Blackboard(ALWAYS_TRUE_CEL)


def build_release_door_tree(
  solution: Any,
  robot: Robot,
  gripper: GripperInterface,
  door_cfg: DoorConfig,
  *,
  measured_deg: float | None,
  park_joints: Sequence[float] | None,
  dwell_seconds: float = 1.0,
  tool_object_name: str = "gripper",
) -> bt.Node:
  """Lets go of the handle, backs off and parks; never touches the door again.

  Without a measured angle it does not park: the belief door may be stale, and
  a park planned around it is not checked. The back-off along the tool's axis
  only leaves the bar. The tree fails only if the release or the back-off
  does; a park that fails leaves the arm backed off (read its joints).

  Args:
      solution: Connected SBL solution.
      robot: Robot adapter of the arm.
      gripper: Gripper adapter.
      door_cfg: The door section of the cell configuration.
      measured_deg: The door's measured angle, written to the belief door
        before the arm moves (best effort); None when it could not be read.
      park_joints: Where the arm goes after backing off, rad. Ignored (no
        park) when `measured_deg` is None; None also means no park.
      dwell_seconds: Wait after the release, for the fingers to clear the bar.
      tool_object_name: World object of the gripper.
  """
  contact = _contact_pairs(door_cfg, tool_object_name)
  children: list[bt.Node] = [
    gripper.build_open_task(name="Door: release the handle"),
    create_dwell_task(
      dwell_seconds, task_name="Door: let the fingers clear the bar"
    ),
  ]
  if measured_deg is not None:
    children.append(
      bt.Fallback(
        name="Door: record the measured angle (best effort)",
        children=[
          build_set_belief_door_task(solution, door_cfg, measured_deg),
          bt.Sequence(name="Door: belief door not updated", children=[]),
        ],
      )
    )
  children.append(
    create_relative_retract_task(
      robot,
      door_cfg.approach_offset_m,
      excluded_collision_pairs=contact,
      task_name=(
        f"Door: back off {door_cfg.approach_offset_m * 100:.1f} cm (-Z tool)"
      ),
    )
  )
  if measured_deg is None or park_joints is None:
    return bt.Sequence(
      name="Release the door and back off (no park)", children=children
    )
  # Once the handle is let go, a park that cannot be planned (a door left
  # part way, say) does not make the release fail: the caller reads the arm's
  # joints to tell whether it parked.
  children.append(
    bt.Fallback(
      name="Park, else stay backed off",
      children=[
        robot.build_move_joint_task(
          joint_space_pb2.JointVec(joints=list(park_joints)),
          name="Park the arm",
        ),
        bt.Sequence(name="No park planned: stay backed off", children=[]),
      ],
    )
  )
  return bt.Sequence(name="Release the door and park", children=children)
