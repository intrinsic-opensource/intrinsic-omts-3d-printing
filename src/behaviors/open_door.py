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

"""Opens, or closes, the printer's door: behavior trees made of installed
skills. `build_open_door_tree` opens it; `build_close_door_tree` (at the end of
this docstring) closes it by the same grasp, swinging back along the opening's
arc.

The tree, in order (skill ids in brackets):

  1. Open the gripper [ai.intrinsic.control_pinch_gripper], so a handle left
     held by an earlier failed run is let go before the arm moves.
  2. Look at the marker and locate the printer, one look pose after the
     other (`door.look_joints`, then `door.look_joints_fallbacks` in order)
     until one succeeds: a move to the joint pose [ai.intrinsic.move_robot,
     motion type ANY], fully collision checked; detect the marker(s)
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
  5. Move to <prefix>_pregrasp (ANY, fully checked), then to <prefix>_grasp
     in one blended JOINT move through points on the approach line (the grasp
     frame backed off along the tool's Z every `APPROACH_STEP_M`), and close
     on the handle. Not a LINEAR move: on the reBot the grasp can be at a
     singularity (the wrist right above the base, joint5's axis on joint1's;
     research/REAL_ARM.md#4-door-open-and-close), where a pose fixes joint1 and
     joint5 only to within a radian and a Cartesian-linear plan fails.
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
     tool's -Z [ai.intrinsic.move_robot, relative]. With
     `door.rest_after_open_deg`, write the belief door there, where the
     hinge leaves it (the real one is biased to its 90 deg stop)
     [ai.intrinsic.update_world]; the belief only, Gazebo's door is not
     synced by it.
  8. With `door.home_joint_configuration`, go home [ai.intrinsic.move_robot,
     joint target, motion type ANY, fully checked]. Every release-and-fail
     path above goes home too, after its back-off and before it fails.

Stop points (`stop_after`), the same tree cut short for trying it step by
step on a real arm:
  - `locate`: steps 1, 2 and 4 (the arc frames, to inspect), then home.
  - `approach`: up to the grasp with the gripper open (step 5 without the
    close), then back to the pre-grasp through the approach's points (JOINT)
    and home.
  - `swing`: the whole tree.

PULL TO OPEN, PUSH ONLY ALONG THE CLOSING ARC, NEVER PRESS, NO LIFT (the
handle's limits, src/core/door.py): the opening tree only ever pulls the bar.
The closing trees push it, but only along an arc about the hinge, and let go
before the door is shut: `build_close_door_tree` runs the opening's arc
backwards from the door's open stop (`door.target_deg`) down to
`door.close_release_deg` (on the real cell a magnet shuts the door from the
release angle, 20 deg; it does from anywhere in 20-40), and the guided closing
below goes from the measured angle down to `unload.close_release_deg` (6 deg,
for the simulation's self-closing hinge). Neither presses the closed door into
its seat or touches the door again once it has let go of it. A push loads the
pane's edge and the stock handle's flange: on the real door the owner accepted
(2026-12-21) that the handle may come off
(research/REAL_ARM.md#4-door-open-and-close). No tree ever lifts the bar upward
(the printed rail is held down only by its weight and friction and would slide
up off the strip). The trees keep to that: the arc is an opening one
(`total_angle_deg = -target_deg`, the bar moving out, away from the printer;
tests/unit/test_door_model.py) about the vertical hinge axis, so the grip point
keeps its height, and the closing trees run level arcs the other way; with
`door.pitch_deg` 0 the grasp and every back-off are level, the grasp approaches
with the gripper open and stops with the bar between the fingers, and every
back-off goes along the tool's -Z, away from the bar (from the grasp through the
approach's points, JOINT; elsewhere a relative LINEAR move). Without a closing
tree the door is closed by hand or, in simulation, with `control_door
--action=close` (a belief-world write) or a simulation reset. The simulation
cannot show a push's or a lift's damage, so keep the rule when changing the
trees.

Guided closing (`build_guide_door_tree`, then `build_release_door_tree`; only
`tools/printer/unload_printer` runs them, in simulation, with the
self-closing hinge): the gripper guides the held bar back along the same arc,
level, from the door's MEASURED angle to a few degrees before closed, and lets
go there; the hinges pull the door shut over the rest. The arm never carries
the door to 0 and never follows it. `handle_grip` is read at the belief door's
angle, so the belief door must hold the measured angle before that tree
starts.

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

Closing (`build_close_door_tree`): the door is assumed open at its stop,
`door.target_deg` (the operator's word on a real cell; there is no sensor).
  1. Open the gripper.
  2. Write the belief door closed, generate the arc frames (exactly the
     opening's: the skill reads the grip point from the belief door), and
     write the belief door back at `door.target_deg`; three update_world
     calls in a Sequence, with the arm still. No look and no locate: at the
     stop the marker faces sideways; the belief printer pose is used (the
     opening run's locate, or the configured pose).
  3. Move to <prefix>_retreat (ANY, fully checked): the opening's retreat,
     backed off from its last waypoint.
  4. Approach the last waypoint <prefix>_wp_(N-1) (the opening's end pose)
     through the approach's points (blended JOINT), close on the handle.
  5. Swing back: one blended JOINT move through the waypoints in reverse,
     from <prefix>_wp_(N-2) down to the one at `door.close_release_deg`
     (<prefix>_grasp at 0), as a Branch on its preplan; then the belief door
     at the release angle (best effort). No shorter fallbacks. A swing that
     cannot be planned releases the handle and backs off through the
     approach's points; one that fails while running releases and backs off
     along tool -Z; both go home and fail.
  6. Release, back off along tool -Z, go home. The belief door stays at the
     release angle (the commanded one; on the real cell the magnet closes
     the rest, unmeasured), or, with `door.rest_after_close_deg`, is
     written there after the back-off (0: the magnet shut it).
Stop points: `approach` (to the grasp with the jaws open, back off, home) and
`swing` (the whole tree).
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
from src.core import door
from src.core.config import AppConfig, DoorConfig, DoorMarkerConfig
from src.hardware.gripper import GripperInterface, build_gripper
from src.hardware.robot import Robot
from src.utils.math_utils import create_transform_node_ref
from src.utils.script_utils import create_dwell_task

# The arc frames are children of the root object.
ROOT_OBJECT = "root"
# Where `build_open_door_tree` may end early, in tree order; the last is the
# whole tree.
STOP_POINTS = ("locate", "approach", "swing")
# Where `build_close_door_tree` may end early; the last is the whole tree.
CLOSE_STOP_POINTS = ("approach", "swing")
# The approach to the grasp, and the back-off from it, go through points this
# far apart (at most) on the approach line, in one blended JOINT move.
APPROACH_STEP_M = 0.015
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


def retreat_frame_name(prefix: str) -> str:
  """generate_arc_frames' retreat frame (the last waypoint, backed off)."""
  return f"{prefix}_retreat"


def waypoint_frame_name(prefix: str, index: int) -> str:
  """generate_arc_frames' waypoint frame `index` (0-based, 2 digits)."""
  return f"{prefix}_wp_{index:02d}"


def approach_distances(door_cfg: DoorConfig) -> list[float]:
  """How far back from the grasp (m) the approach's points are, in the order
  the approach passes them: equal steps of at most `APPROACH_STEP_M` from
  the pre-grasp (`approach_offset_m`, not included) to the grasp (0)."""
  total = door_cfg.approach_offset_m
  n = max(1, math.ceil(total / APPROACH_STEP_M - 1e-9))
  return [total * (n - i) / n for i in range(1, n + 1)]


def _backed_off(
  distance: float,
) -> (
  tuple[tuple[float, float, float], tuple[float, float, float, float]] | None
):
  """The grasp frame's offset `distance` back along its Z (the tool's
  approach axis), or None at the grasp itself."""
  if distance <= 0.0:
    return None
  return ((0.0, 0.0, -distance), (0.0, 0.0, 0.0, 1.0))


def build_approach_task(
  robot: Robot,
  door_cfg: DoorConfig,
  contact: Sequence[tuple[str, str]],
  grasp_frame: str | None = None,
) -> bt.Node:
  """From the pre-grasp to the grasp (`grasp_frame`, default
  <prefix>_grasp), one blended JOINT move through the points of
  `approach_distances` (see the module docstring, step 5)."""
  grasp = grasp_frame or grasp_frame_name(door_cfg.frame_prefix)
  distances = approach_distances(door_cfg)
  return robot.build_move_blended_cartesian_task(
    [(ROOT_OBJECT, grasp)] * len(distances),
    motion_type="JOINT",
    target_frame_offsets=[_backed_off(d) for d in distances],
    excluded_collision_pairs=contact,
    name=f"Door: move to the grasp ({len(distances)} points, JOINT)",
    joint_tightness_rad=door_cfg.joint_tightness_rad,
  )


def build_back_off_grasp_task(
  robot: Robot,
  door_cfg: DoorConfig,
  contact: Sequence[tuple[str, str]],
  why: str,
  grasp_frame: str | None = None,
) -> bt.Node:
  """From the grasp (`grasp_frame`, default <prefix>_grasp) back to the
  pre-grasp along the tool's -Z: the approach's points in reverse, one
  blended JOINT move."""
  grasp = grasp_frame or grasp_frame_name(door_cfg.frame_prefix)
  distances = [*reversed(approach_distances(door_cfg)[:-1])]
  distances.append(door_cfg.approach_offset_m)
  return robot.build_move_blended_cartesian_task(
    [(ROOT_OBJECT, grasp)] * len(distances),
    motion_type="JOINT",
    target_frame_offsets=[_backed_off(d) for d in distances],
    excluded_collision_pairs=contact,
    name=f"Door: back off the handle ({why})",
    joint_tightness_rad=door_cfg.joint_tightness_rad,
  )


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
            motion_type="ANY",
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
    return _arc_frames_task(
      solution,
      door_cfg,
      -door_cfg.target_deg,
      door_cfg.num_waypoints,
      door_cfg.frame_prefix,
    )
  return _arc_frames_task(
    solution,
    door_cfg,
    closing_deg,
    closing_waypoints(closing_deg),
    CLOSE_FRAME_PREFIX,
  )


def _arc_frames_task(
  solution: Any,
  door_cfg: DoorConfig,
  total_deg: float,
  count: int,
  prefix: str,
  *,
  cap_turn: bool = True,
  name: str | None = None,
) -> bt.Node:
  """generate_arc_frames from the belief door's current angle, turning by
  `total_deg` (negative opens) in `count` waypoints under `prefix`.

  `cap_turn`: end the grip's turn on the bar at
  `door.end_angle_to_radius_deg`, as the opening does.
  """
  arc_skill = solution.skills.ai.omts.generate_arc_frames
  orientation_cls = arc_skill.omts.motion.ToolOrientation
  orientation_args: dict[str, Any] = {}
  if cap_turn and door_cfg.end_angle_to_radius_deg is not None:
    orientation_args["end_angle_to_radius_deg"] = (
      door_cfg.end_angle_to_radius_deg
    )
  orientation = orientation_cls(
    mode=getattr(orientation_cls.Mode, door_cfg.orientation_mode),
    azimuth_deg=door_cfg.azimuth_deg,
    pitch_deg=door_cfg.pitch_deg,
    **orientation_args,
  )
  printer = door_cfg.printer_object_name
  action = arc_skill(
    pivot_frame=create_transform_node_ref(printer, door_cfg.hinge_frame_name),
    grip_frame=create_transform_node_ref(printer, door_cfg.grip_frame_name),
    radial_origin_frame=create_transform_node_ref(
      door_cfg.radial_origin_object_name, door_cfg.radial_origin_frame_name
    ),
    total_angle_deg=total_deg,
    num_waypoints=count,
    orientation=orientation,
    grip_depth_m=door_cfg.grip_depth_m,
    approach_offset_m=door_cfg.approach_offset_m,
    frame_prefix=prefix,
  )
  return bt.Task(
    action=action,
    name=name
    or (
      f"Door: generate the arc frames ({abs(total_deg):g} deg, {count}"
      " waypoints)"
    ),
  )


def closing_waypoints(closing_deg: float) -> int:
  """Waypoints of a closing arc: steps of at most CLOSE_MAX_STEP_DEG."""
  return max(1, math.ceil(closing_deg / CLOSE_MAX_STEP_DEG - 1e-9))


def build_set_belief_door_task(
  solution: Any,
  door_cfg: DoorConfig,
  angle_deg: float,
  name: str | None = None,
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
    name=name or f"Door: belief door at {angle_deg:.0f} deg",
  )


class BeliefOpenWidthGripper(GripperInterface):
  """A gripper whose opens are followed by setting the belief fingers to a
  narrower width (`door.open_width_m` with the sim's pinch gripper).

  The pinch gripper only grasps or releases: a release opens its fingers to
  their limit, in Gazebo and in the belief world. At 90 deg a full opening
  reaches the handle's rail, and every plan after the release starts in
  collision. This wrapper writes the narrower width into the belief world
  after each open, so the plans see the fingers as the real jaws would be;
  Gazebo's fingers still open to their limit (the sim does not model their
  contact with the rail).
  """

  def __init__(
    self,
    solution: Any,
    gripper: GripperInterface,
    *,
    object_name: str,
    joint_names: Sequence[str],
    width_m: float,
  ) -> None:
    """Wraps `gripper`.

    Args:
        solution: Connected SBL solution (its `update_world` skill).
        gripper: The adapter that opens and closes the fingers.
        object_name: The gripper's world object.
        joint_names: Its finger joints, each set to `width_m / 2` (0 closed,
          as the sim reBot gripper's).
        width_m: The width between the fingers after an open, meters.
    """
    self._solution = solution
    self._gripper = gripper
    self._object_name = object_name
    self._joint_names = tuple(joint_names)
    self._width_m = width_m

  def build_belief_width_task(self) -> bt.Node:
    """Sets the belief fingers (only them) to the width."""
    update = object_world_updates_pb2.ObjectWorldUpdate(
      update_object_joints=object_world_updates_pb2.UpdateObjectJointsRequest(
        object=object_world_refs_pb2.ObjectReference(
          by_name=object_world_refs_pb2.ObjectReferenceByName(
            object_name=self._object_name
          )
        ),
        joint_names=list(self._joint_names),
        joint_positions=[self._width_m / 2.0] * len(self._joint_names),
      )
    )
    return bt.Task(
      action=self._solution.skills.ai.intrinsic.update_world(update=update),
      name=f"Belief fingers at {self._width_m * 1000:.0f} mm",
    )

  def build_open_task(self, name: str | None = None) -> bt.Node:
    """The wrapped open, then the belief fingers at the width."""
    open_task = self._gripper.build_open_task(name=name)
    return bt.Sequence(
      name=open_task.name,
      children=[open_task, self.build_belief_width_task()],
    )

  def build_close_task(self, name: str | None = None) -> bt.Node:
    """The wrapped close."""
    return self._gripper.build_close_task(name=name)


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
    # The pick's hold check is not the door's: its range must lie between
    # the pick's widths, not the door's, and the door never runs it.
    widths.update(hold_min_width_m=None, hold_max_width_m=None)
    gripper_cfg = dataclasses.replace(gripper_cfg, **widths)
  gripper = build_gripper(solution, gripper_cfg)
  if open_width is not None and gripper_cfg.type == "pinch":
    return BeliefOpenWidthGripper(
      solution,
      gripper,
      object_name=config.robot.tool_object_name,
      joint_names=PINCH_FINGER_JOINTS,
      width_m=open_width,
    )
  return gripper


OPEN_DOOR_NAME = "Open the printer door"
CLOSE_DOOR_NAME = "Close the printer door"


def build_door_cycle_nodes(
  solution: Any, robot: Robot, config: AppConfig
) -> tuple[bt.Node, bt.Node]:
  """The whole opening and closing trees, for a cycle between them
  (`cycle.with_door`; research/CLUSTER_DOOR_CYCLE.md).

  Both use the door's gripper (`build_door_gripper`), and both start and end
  at `door.home_joint_configuration`.

  Raises:
      ValueError: The config has no `door` section.
  """
  door_cfg = config.door
  if door_cfg is None:
    raise ValueError(f"Cell '{config.cell_name}' has no 'door' section.")
  gripper = build_door_gripper(solution, config, door_cfg)
  tool = config.robot.tool_object_name
  return (
    build_open_door_tree(
      solution,
      robot,
      gripper,
      door_cfg,
      tool_object_name=tool,
      name=OPEN_DOOR_NAME,
    ),
    build_close_door_tree(
      solution,
      robot,
      gripper,
      door_cfg,
      tool_object_name=tool,
      name=CLOSE_DOOR_NAME,
    ),
  )


def build_door_rest_task(
  solution: Any, door_cfg: DoorConfig, rest_deg: float | None
) -> list[bt.Node]:
  """The belief door where the hinge leaves it once the arm has let go and
  backed off (a list of one), or an empty list for None
  (`door.rest_after_open_deg`, `door.rest_after_close_deg`). Only the belief
  world: nothing syncs a belief joint write to Gazebo."""
  if rest_deg is None:
    return []
  return [
    build_set_belief_door_task(
      solution,
      door_cfg,
      rest_deg,
      name=f"Door: the hinge leaves the door at {rest_deg:g} deg",
    )
  ]


def build_go_home_task(
  robot: Robot, door_cfg: DoorConfig, why: str | None = None
) -> list[bt.Node]:
  """The move to `door.home_joint_configuration` (a list of one), fully
  collision checked, or an empty list without one."""
  home = door_cfg.home_joint_configuration
  if home is None:
    return []
  suffix = f" ({why})" if why else ""
  return [
    robot.build_move_joint_task(
      home, name=f"Door: go {home}{suffix}", motion_type="ANY"
    )
  ]


def _give_up(
  robot: Robot,
  gripper: GripperInterface,
  door_cfg: DoorConfig,
  contact: Sequence[tuple[str, str]],
  why: str,
  message: str,
  *,
  at_grasp: bool = False,
  grasp_frame: str | None = None,
  outcome: str = "opened",
) -> bt.Node:
  """Releases the handle, backs off along tool -Z, goes home (if configured)
  and fails the tree. `at_grasp`: the arm is at the grasp (`grasp_frame`,
  default <prefix>_grasp), so the back-off goes through the approach's points
  (JOINT) rather than a relative LINEAR move. `outcome`: what the failure
  node says did not happen ("opened" or "closed")."""
  back_off = (
    build_back_off_grasp_task(robot, door_cfg, contact, why, grasp_frame)
    if at_grasp
    else create_relative_retract_task(
      robot,
      door_cfg.approach_offset_m,
      excluded_collision_pairs=contact,
      task_name=f"Door: back off the handle ({why})",
    )
  )
  return bt.Sequence(
    name=f"Door: {why}",
    children=[
      gripper.build_open_task(name=f"Door: release the handle ({why})"),
      back_off,
      *build_go_home_task(robot, door_cfg, why),
      bt.Fail(failure_message=message, name=f"Door: not {outcome} ({why})"),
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
        at_grasp=True,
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
  stop_after: str = "swing",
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
      stop_after: One of `STOP_POINTS`: where the tree ends (see the module
        docstring); `'swing'` is the whole tree.

  Returns:
      A Sequence node; wrap it in `bt.BehaviorTree` to run it.

  Raises:
      ValueError: `stop_after` is not one of `STOP_POINTS`.
  """
  if stop_after not in STOP_POINTS:
    raise ValueError(
      f"stop_after must be one of {list(STOP_POINTS)}, got '{stop_after}'."
    )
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
        motion_type="ANY",
      )
    )
  children.append(build_generate_arc_frames_task(solution, door_cfg))
  if stop_after == "locate":
    children += build_go_home_task(robot, door_cfg, "stop after locate")
    return bt.Sequence(name=name, children=children)
  children += [
    create_move_to_frame_task(
      robot,
      pregrasp_frame_name(prefix),
      ROOT_OBJECT,
      motion_type="ANY",
      task_name="Door: move to the pre-grasp (ANY)",
    ),
    build_approach_task(robot, door_cfg, contact),
  ]
  if stop_after == "approach":
    children += [
      build_back_off_grasp_task(
        robot, door_cfg, contact, "stop after approach"
      ),
      *build_go_home_task(robot, door_cfg, "stop after approach"),
    ]
    return bt.Sequence(name=name, children=children)
  children += [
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
    *build_door_rest_task(solution, door_cfg, door_cfg.rest_after_open_deg),
    *build_go_home_task(robot, door_cfg),
  ]
  return bt.Sequence(name=name, children=children)


def close_grasp_frame_name(door_cfg: DoorConfig) -> str:
  """The closing grasp: the opening arc's last waypoint, the door at
  `door.target_deg`."""
  return waypoint_frame_name(door_cfg.frame_prefix, door_cfg.num_waypoints - 1)


def check_close_release(door_cfg: DoorConfig) -> None:
  """Raises ValueError unless `door.close_release_deg` is below `target_deg`
  and on one of the arc's waypoints (a multiple of `target_deg /
  num_waypoints`), or 0.

  The closing tree needs it; DoorConfig checks only that it is not negative,
  so a config whose `target_deg` the opening alone overrides
  (`open_door_bt --target_deg`) still loads.
  """
  release = door_cfg.close_release_deg
  if not 0.0 <= release < door_cfg.target_deg:
    raise ValueError(
      "door.close_release_deg must be in [0, door.target_deg), got "
      f"{release} (target {door_cfg.target_deg})."
    )
  step = door_cfg.target_deg / door_cfg.num_waypoints
  steps = release / step
  if abs(steps - round(steps)) > 1e-6:
    raise ValueError(
      "door.close_release_deg must be on one of the arc's waypoints (a "
      f"multiple of {step:g} deg), got {release}."
    )


def close_swing_frames(door_cfg: DoorConfig) -> list[str]:
  """The closing swing's frames, in the order the arm passes them: the
  opening arc's waypoints in reverse, from the one before the closing grasp
  down to the one at `door.close_release_deg` (<prefix>_grasp at 0).

  `check_close_release` keeps the release angle on a waypoint, below the
  target; the rounding only absorbs its tolerance.
  """
  n = door_cfg.num_waypoints
  # Waypoint i is at target * (i + 1) / n; the release is at index r.
  r = round(door_cfg.close_release_deg * n / door_cfg.target_deg) - 1
  return reversed_arc_frames(door_cfg.frame_prefix, n, r)


def reversed_arc_frames(prefix: str, n: int, release_index: int) -> list[str]:
  """An arc of `n` waypoints passed backwards: from the waypoint before the
  last (the grasp, at the arc's end) down to waypoint `release_index`, or to
  <prefix>_grasp (the arc's start) when it is below 0."""
  frames = [
    waypoint_frame_name(prefix, i)
    for i in range(n - 2, max(release_index, 0) - 1, -1)
  ]
  if release_index < 0:
    frames.append(grasp_frame_name(prefix))
  return frames


def build_close_swing_subtree(
  solution: Any,
  robot: Robot,
  gripper: GripperInterface,
  door_cfg: DoorConfig,
  contact: Sequence[tuple[str, str]],
) -> bt.Node:
  """The closing swing, as a Branch on its preplan (see the module
  docstring, closing step 5)."""
  release = door_cfg.close_release_deg
  label = f"{release:g} deg"
  frames = close_swing_frames(door_cfg)
  swing = robot.build_move_blended_cartesian_task(
    [(ROOT_OBJECT, frame) for frame in frames],
    motion_type="JOINT",
    excluded_collision_pairs=contact,
    name=f"Door: swing closed to {label} ({len(frames)} waypoints, JOINT)",
    joint_tightness_rad=door_cfg.joint_tightness_rad,
  )
  plan = robot.build_preplan_task(
    swing, name=f"Door: plan the swing closed to {label}"
  )
  run = bt.Fallback(
    name=f"Door: swing closed to {label}",
    children=[
      bt.Sequence(
        name=f"Door: swing closed to {label} and record it",
        children=[
          swing,
          # Best effort: a failed belief write is not a failed swing.
          bt.Fallback(
            name=f"Door: record the door at {label} (best effort)",
            children=[
              build_set_belief_door_task(solution, door_cfg, release),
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
        "closing swing failed",
        "The closing swing passed its preplan but move_robot failed (its own"
        " plan or while executing); the door may be partly closed and the"
        " belief door is not updated",
        outcome="closed",
      ),
    ],
  )
  return bt.Branch(
    name=f"Door: swing closed to {label} if it can be planned",
    if_condition=bt.SubTreeCondition(plan),
    then_child=run,
    else_child=_give_up(
      robot,
      gripper,
      door_cfg,
      contact,
      "no closing swing plannable",
      "The closing swing could not be planned",
      at_grasp=True,
      grasp_frame=close_grasp_frame_name(door_cfg),
      outcome="closed",
    ),
  )


def build_close_door_tree(
  solution: Any,
  robot: Robot,
  gripper: GripperInterface,
  door_cfg: DoorConfig,
  *,
  tool_object_name: str = "gripper",
  name: str = "Close the printer door",
  stop_after: str = "swing",
) -> bt.Node:
  """Builds the door-closing tree (see the module docstring, "Closing").

  The door must be open at `door.target_deg` (its stop) when it starts.

  Args:
      solution: Connected SBL solution (its skills and resources).
      robot: Robot adapter of the arm.
      gripper: Gripper adapter.
      door_cfg: The door section of the cell configuration.
      tool_object_name: World object of the gripper; only its contact with the
        handle is excluded from collision checking.
      name: Name of the returned Sequence.
      stop_after: One of `CLOSE_STOP_POINTS`; `'swing'` is the whole tree.

  Returns:
      A Sequence node; wrap it in `bt.BehaviorTree` to run it.

  Raises:
      ValueError: `stop_after` is not one of `CLOSE_STOP_POINTS`, or
        `door.close_release_deg` is not a waypoint below `door.target_deg`
        (`check_close_release`).
  """
  if stop_after not in CLOSE_STOP_POINTS:
    raise ValueError(
      f"stop_after must be one of {list(CLOSE_STOP_POINTS)}, got"
      f" '{stop_after}'."
    )
  check_close_release(door_cfg)
  contact = _contact_pairs(door_cfg, tool_object_name)
  grasp = close_grasp_frame_name(door_cfg)
  target = door_cfg.target_deg
  children: list[bt.Node] = [
    gripper.build_open_task(name="Door: open the gripper"),
    bt.Sequence(
      name="Door: the opening's arc frames, the arm still",
      children=[
        build_set_belief_door_task(
          solution,
          door_cfg,
          0.0,
          name="Door: belief door closed, for the frames",
        ),
        build_generate_arc_frames_task(solution, door_cfg),
        build_set_belief_door_task(
          solution,
          door_cfg,
          target,
          name=f"Door: belief door back at {target:g} deg",
        ),
      ],
    ),
    create_move_to_frame_task(
      robot,
      retreat_frame_name(door_cfg.frame_prefix),
      ROOT_OBJECT,
      motion_type="ANY",
      task_name="Door: move to the closing pre-grasp (ANY)",
    ),
    build_approach_task(robot, door_cfg, contact, grasp),
  ]
  if stop_after == "approach":
    children += [
      build_back_off_grasp_task(
        robot, door_cfg, contact, "stop after approach", grasp
      ),
      *build_go_home_task(robot, door_cfg, "stop after approach"),
    ]
    return bt.Sequence(name=name, children=children)
  children += [
    gripper.build_close_task(name="Door: close on the handle"),
    build_close_swing_subtree(solution, robot, gripper, door_cfg, contact),
    gripper.build_open_task(name="Door: release the handle"),
    create_relative_retract_task(
      robot,
      door_cfg.approach_offset_m,
      excluded_collision_pairs=contact,
      task_name=(
        f"Door: retreat {door_cfg.approach_offset_m * 100:.1f} cm (-Z tool)"
      ),
    ),
    *build_door_rest_task(solution, door_cfg, door_cfg.rest_after_close_deg),
    *build_go_home_task(robot, door_cfg),
  ]
  return bt.Sequence(name=name, children=children)


def closing_prefix(waypoints: int) -> str:
  """The frame prefix of the guide's arc of `waypoints` waypoints: the
  opening's arc, from the closed door to the measured angle."""
  return f"{CLOSE_FRAME_PREFIX}_n{waypoints}"


def held_prefix(waypoints: int) -> str:
  """The frame prefix of the held corrective step's arc."""
  return f"{CLOSE_FRAME_PREFIX}_held_n{waypoints}"


def _check_closing(start_deg: float, release_deg: float) -> None:
  if not 0.0 < release_deg < start_deg <= 180.0:  # False for NaN
    raise ValueError(
      "closing needs 0 < release_deg < start_deg <= 180, got start"
      f" {start_deg} and release {release_deg}"
    )


def reverse_swing_frames(
  start_deg: float, release_deg: float, waypoints: int
) -> list[str]:
  """The guide's swing: the opening arc's waypoints in reverse, from the one
  before the grasp (the last, at `start_deg`) down to the release waypoint
  (`door.reverse_release`)."""
  release, _ = door.reverse_release(start_deg, release_deg, waypoints)
  return reversed_arc_frames(closing_prefix(waypoints), waypoints, release)


def _closing_swing(
  robot: Robot,
  door_cfg: DoorConfig,
  contact: Sequence[tuple[str, str]],
  label: str,
  frames: Sequence[str],
) -> bt.Node:
  return robot.build_move_blended_cartesian_task(
    [(ROOT_OBJECT, frame) for frame in frames],
    motion_type="JOINT",
    excluded_collision_pairs=contact,
    name=f"Door: guide from {label} ({len(frames)} waypoints, JOINT)",
    joint_tightness_rad=door_cfg.joint_tightness_rad,
  )


def _guide_moves(
  robot: Robot,
  door_cfg: DoorConfig,
  contact: Sequence[tuple[str, str]],
  start_deg: float,
  release_deg: float,
  waypoints: int,
) -> tuple[bt.Node, bt.Node, str]:
  """The guide's two motions, as it runs them and as they are planned, and
  their label.

  The grasp (LINEAR, from the arc's retreat to its last waypoint, the bar at
  `start_deg`) and the swing (blended JOINT, the opening's waypoints in
  reverse). One builder for both trees: the plan is of exactly the calls that
  run.
  """
  _, let_go = door.reverse_release(start_deg, release_deg, waypoints)
  label = f"{start_deg:.1f} to {let_go:.1f} deg"
  grasp = create_move_to_frame_task(
    robot,
    waypoint_frame_name(closing_prefix(waypoints), waypoints - 1),
    ROOT_OBJECT,
    motion_type="LINEAR",
    excluded_collision_pairs=contact,
    task_name="Door: move to the handle (LINEAR)",
  )
  frames = reverse_swing_frames(start_deg, release_deg, waypoints)
  return grasp, _closing_swing(robot, door_cfg, contact, label, frames), label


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
  """Opens the gripper, writes the guide's arcs, goes to the pre-grasp.

  Each arc is the opening's own (same origin, same capped grip turn), from
  the closed door to `start_deg`, the measured angle, in one layout's number
  of waypoints, under its own prefix: the frames are generated with the belief
  door closed, which is then put back at `start_deg` (also when generating
  fails). The guide passes the arc backwards, so it plans where the opening
  did. The pre-grasp is the arc's retreat, where the opening's back-off ended:
  `approach_offset_m` off the bar; the move to it has no collision exclusion,
  so it touches nothing.
  """
  _check_closing(start_deg, release_deg)
  if not layouts:
    raise ValueError("at least one closing layout is needed")
  arcs = bt.Fallback(
    name="Door: the opening's arcs, the arm still",
    children=[
      bt.Sequence(
        name="Door: write the arcs from the closed door",
        children=[
          build_set_belief_door_task(
            solution,
            door_cfg,
            0.0,
            name="Door: belief door closed, for the frames",
          ),
          *(
            _arc_frames_task(
              solution,
              door_cfg,
              -start_deg,
              n,
              closing_prefix(n),
              name=(
                f"Door: generate the opening's arc ({start_deg:.1f} deg,"
                f" {n} waypoints)"
              ),
            )
            for n in layouts
          ),
          build_set_belief_door_task(
            solution,
            door_cfg,
            start_deg,
            name=f"Door: belief door back at {start_deg:.1f} deg",
          ),
        ],
      ),
      bt.Sequence(
        name="Door: no arcs; belief door put back",
        children=[
          build_set_belief_door_task(
            solution,
            door_cfg,
            start_deg,
            name=f"Door: belief door back at {start_deg:.1f} deg (failed)",
          ),
          bt.Fail(
            failure_message="The closing arcs could not be generated",
            name="Door: no closing arcs",
          ),
        ],
      ),
    ],
  )
  return bt.Sequence(
    name=f"Approach the handle at {start_deg:.1f} deg",
    children=[
      gripper.build_open_task(name="Door: open the gripper"),
      arcs,
      create_move_to_frame_task(
        robot,
        retreat_frame_name(closing_prefix(layouts[0])),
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
  """Plans (moves nothing) the guide's grasp and swing of one layout.

  Exactly the two move_robot calls `build_guide_door_tree` runs, with the
  same parameters, planned in order: the swing from where the grasp ends. The
  plan sees the gripper as it is at the pre-grasp (open); the swing runs with
  it closed on the bar.
  """
  _check_closing(start_deg, release_deg)
  contact = _contact_pairs(door_cfg, tool_object_name)
  grasp, swing, label = _guide_moves(
    robot, door_cfg, contact, start_deg, release_deg, waypoints
  )
  return robot.build_preplan_task(
    [grasp, swing],
    name=f"Door: plan the grasp and the swing from {label} ({waypoints} wp)",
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
  """Takes the handle and guides the door to its release, still held.

  Not held: the arm is at the pre-grasp of `build_approach_handle_tree`, and
  `build_plan_guide_tree` planned this layout's two motions there; nothing was
  touched before. This tree grasps (LINEAR), closes and swings back along the
  opening's arc in one JOINT motion to the waypoint nearest `release_deg`
  (`door.reverse_release`), with no shorter alternative: a door left half way
  is worse than one left open. It ends, also when it fails after the grasp,
  with the gripper closed on the bar: `build_release_door_tree` must follow.

  Held (the one corrective step): the bar is in the gripper at `start_deg`;
  an arc is generated from there to `release_deg` and followed.

  Args:
      solution: Connected SBL solution (its skills and resources).
      robot: Robot adapter of the arm. The printer must be in the belief world
        when this is called, so the handle's exclusion resolves.
      gripper: Gripper adapter.
      door_cfg: The door section of the cell configuration.
      start_deg: The measured door angle.
      release_deg: The door angle to let go at, above 0.
      waypoints: The layout that was planned (not held); held: None, the
        fewest waypoints of at most CLOSE_MAX_STEP_DEG.
      tool_object_name: World object of the gripper.
      held: The bar is already in the gripper at `start_deg`.

  Raises:
      ValueError: The angles are not 0 < release < start <= 180, or no layout
        is given when not held.
  """
  _check_closing(start_deg, release_deg)
  contact = _contact_pairs(door_cfg, tool_object_name)
  if held:
    closing = start_deg - release_deg
    n = waypoints or closing_waypoints(closing)
    label = f"{start_deg:.1f} to {release_deg:.1f} deg"
    prefix = held_prefix(n)
    return bt.Sequence(
      name=f"Guide the held door from {label}",
      children=[
        _arc_frames_task(
          solution,
          door_cfg,
          closing,
          n,
          prefix,
          cap_turn=False,
          name=(
            f"Door: generate the closing arc ({closing:g} deg, {n} waypoints)"
          ),
        ),
        _closing_swing(
          robot,
          door_cfg,
          contact,
          label,
          [waypoint_frame_name(prefix, i) for i in range(n)],
        ),
      ],
    )
  if waypoints is None:
    raise ValueError("a planned layout (waypoints) is needed to grasp")
  grasp, swing, label = _guide_moves(
    robot, door_cfg, contact, start_deg, release_deg, waypoints
  )
  return bt.Sequence(
    name=f"Guide the door from {label}",
    children=[
      grasp,
      gripper.build_close_task(name="Door: close on the handle"),
      swing,
    ],
  )


def _park_tasks(robot: Robot, park_joints: Sequence[float]) -> list[bt.Node]:
  """The park: the straight joint move, else one the planner routes around
  the open door (both fully collision checked)."""
  target = joint_space_pb2.JointVec(joints=list(park_joints))
  return [
    robot.build_move_joint_task(target, name="Park the arm"),
    robot.build_move_joint_task(
      target, name="Park the arm (planned around)", motion_type="ANY"
    ),
  ]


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
          *_park_tasks(robot, park_joints),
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
        *_park_tasks(robot, park_joints),
        bt.Sequence(name="No park planned: stay backed off", children=[]),
      ],
    )
  )
  return bt.Sequence(name="Release the door and park", children=children)
