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


"""Trees of the explore-and-unload flow, one per operation.

`tools/printer/unload_printer` runs them one after the other, each as its own
operation, and measures and checks between them (docs/ARCHITECTURE.md, "Host
sequenced operations"). Every builder returns a plain node, so the trees can be
merged into one later. Opening and closing the door is `open_door.py`.

* `build_scan_tree`: looks for the printer's marker. The printer is not in the
  belief world yet, so the moves are not checked against it: they only go between
  the configured, offline-checked joint poses, in their order, and a move that
  fails stops the tree. Only a failed detection goes on to the next pose.
* `build_spawn_printer_tree`, `build_spawn_object_task`: put a measured object
  into the belief world from its installed asset. The simulation is not touched.
* `build_look_at_bed_tree`, `build_find_handle_tree`: look, and locate the part
  or the open door's handle. They write nothing to the world.
* `build_pick_part_tree`: grasps the located part, lifts it straight up and
  takes it out of the printer level, along the printer's +y.

The measuring trees leave their result on the operation's blackboard under
SCAN_RESULT, PART_RESULT and HANDLE_RESULT.
"""

import dataclasses
import math
from typing import Any

from intrinsic.assets.proto import id_pb2
from intrinsic.icon.proto import joint_space_pb2
from intrinsic.math.proto import (
  point_pb2,
  pose_pb2,
  quaternion_pb2,
  vector3_pb2,
)
from intrinsic.solutions import behavior_tree as bt
from intrinsic.world.proto import (
  object_world_refs_pb2,
  object_world_updates_pb2,
)

from src.behaviors.motions import create_move_to_frame_task
from src.behaviors.open_door import build_set_belief_door_task
from src.behaviors.pick import build_grasp_and_retract_tasks
from src.core import door, grasp_math, outfeed, poses
from src.core.config import (
  AppConfig,
  DoorConfig,
  UnloadConfig,
  UnloadPartConfig,
)
from src.core.door import HANDLE_BAR_REST_Q_RAD
from src.hardware.gripper import GripperInterface
from src.hardware.robot import Robot
from src.utils.math_utils import create_transform_node_ref
from src.utils.script_utils import create_dwell_task

ROOT_OBJECT = "root"
PART_OBJECT = "unload_part"
# The held part's way out of the printer, written for each pick.
LIFT_FRAME = "unload_lift"
RETRACT_FRAME = "unload_retract"
# Root frame the closing arc points the tool away from when the door is near
# 90 deg (unload.close_low_*), written at the measured printer.
CLOSE_LOW_ORIGIN_FRAME = "door_close_low_origin"
CRANK_JOINT = "crank_pivot"

# Blackboard keys. Every try of a tree writes the same key, so the caller reads
# one; a failed skill writes nothing.
SCAN_RESULT = "unload_scan"
PART_RESULT = "unload_part_fit"
HANDLE_RESULT = "unload_handle"

# The door angles the open door's handle is looked for at, degrees.
HANDLE_SEARCH_DEG = (75.0, door.THETA_MAX_DEG)


def unload_config(config: AppConfig) -> UnloadConfig:
  """The `unload` section of a cell that has all the flow needs."""
  missing = [
    key for key in ("unload", "door", "outfeed") if getattr(config, key) is None
  ]
  if missing:
    raise ValueError(
      f"Cell '{config.cell_name}' has no {' and no '.join(missing)} section"
    )
  if len(config.unload.outfeed_positions) != len(config.outfeed.spots):
    raise ValueError(
      f"unload.outfeed_positions has {len(config.unload.outfeed_positions)}"
      f" entries for {len(config.outfeed.spots)} outfeed.spots"
    )
  return config.unload


def part_config(config: AppConfig, part: UnloadPartConfig) -> AppConfig:
  """The cell's config for handling `part`, spawned as PART_OBJECT."""
  return dataclasses.replace(
    config,
    cycle=dataclasses.replace(config.cycle, workpiece_id=PART_OBJECT),
    grasp=dataclasses.replace(
      config.grasp, yaw_symmetry_degrees=part.yaw_symmetry_degrees
    ),
  )


def pose_proto(pose: poses.Pose) -> pose_pb2.Pose:
  (x, y, z), (qx, qy, qz, qw) = pose
  return pose_pb2.Pose(
    position=point_pb2.Point(x=x, y=y, z=z),
    orientation=quaternion_pb2.Quaternion(x=qx, y=qy, z=qz, w=qw),
  )


def _joint_move(robot: Robot, joints: tuple[float, ...], name: str) -> bt.Node:
  return robot.build_move_joint_task(
    joint_space_pb2.JointVec(joints=list(joints)), name=name
  )


def _look_in_turn(
  moves: list[bt.Node], detections: list[bt.Node], label: str, failure: str
) -> bt.Node:
  """move, then detect or (the next move, then detect or (...)).

  Nested rather than one Fallback over [move, detect] pairs: there a failed move
  would also go on to the next pose, from wherever the arm stopped.
  """
  node: bt.Node = bt.Fail(
    failure_message=failure, name=f"{label}: not found from any pose"
  )
  count = len(moves)
  for index in reversed(range(count)):
    node = bt.Sequence(
      name=f"{label}: from pose {index + 1}/{count}",
      children=[
        moves[index],
        bt.Fallback(
          name=f"{label}: here, or from the next pose ({index + 1}/{count})",
          children=[detections[index], node],
        ),
      ],
    )
  return node


def build_scan_tree(solution: Any, robot: Robot, config: AppConfig) -> bt.Node:
  """Looks for the printer's marker from each scan pose until it is found."""
  unload = unload_config(config)
  door_cfg = config.door
  moves, detections = [], []
  count = len(unload.scan_joints)
  for index, joints in enumerate(unload.scan_joints):
    suffix = f"({index + 1}/{count})"
    moves.append(
      _joint_move(robot, joints, f"Scan: move to scan pose {suffix}")
    )
    detect = solution.skills.ai.omts.detect_aruco_markers(
      camera=solution.resources[door_cfg.camera_name],
      rgb_sensor=door_cfg.rgb_sensor,
      marker_ids=[marker.id for marker in door_cfg.markers],
      marker_size_m=door_cfg.marker_size_m,
      printer_t_marker=[
        pose_proto((marker.position, marker.quaternion))
        for marker in door_cfg.markers
      ],
      return_value_key=SCAN_RESULT,
    )
    detections.append(
      bt.Sequence(
        name=f"Scan: settle and detect {suffix}",
        children=[
          create_dwell_task(
            unload.settle_seconds, task_name=f"Scan: settle {suffix}"
          ),
          bt.Task(action=detect, name=f"Scan: detect the marker {suffix}"),
        ],
      )
    )
  return _look_in_turn(
    moves,
    detections,
    "Scan",
    f"The printer's marker was not found from any of the {count} scan poses",
  )


def build_spawn_object_task(
  solution: Any,
  *,
  asset_id: str,
  object_name: str,
  root_t_object: poses.Pose,
) -> bt.Node:
  """Creates `object_name` in the belief world from an installed asset.

  Raises:
      ValueError: The asset id is not `<package>.<name>`, or the pose is not
        finite.
  """
  package, _, name = asset_id.rpartition(".")
  if not package or not name:
    raise ValueError(f"asset_id must be <package>.<name>, got '{asset_id}'")
  if not poses.is_finite(root_t_object):
    raise ValueError(f"the pose of {object_name} is not finite")
  action = solution.skills.ai.intrinsic.create_object(
    object_to_create=id_pb2.Id(package=package, name=name),
    object_names=[object_name],
    create_at_frame=create_transform_node_ref(ROOT_OBJECT),
    attach_to_create_at_frame=False,
    poses=[pose_proto(root_t_object)],
  )
  return bt.Task(action=action, name=f"Create {object_name} from {asset_id}")


def _write_frame(solution: Any, frame: str, pose: poses.Pose) -> bt.Node:
  """Moves an existing frame of the root object to `pose`."""
  node = create_transform_node_ref(ROOT_OBJECT, frame)
  update = object_world_updates_pb2.ObjectWorldUpdate(
    update_transform=object_world_updates_pb2.UpdateTransformRequest(
      node_a=create_transform_node_ref(ROOT_OBJECT),
      node_b=node,
      node_to_update=node,
      a_t_b=pose_proto(pose),
    )
  )
  return bt.Task(
    action=solution.skills.ai.intrinsic.update_world(update=update),
    name=f"Write frame {frame}",
  )


def _set_crank(solution: Any, door_cfg: DoorConfig) -> bt.Node:
  update = object_world_updates_pb2.ObjectWorldUpdate(
    update_object_joint=object_world_updates_pb2.UpdateObjectJointRequest(
      object=object_world_refs_pb2.ObjectReference(
        by_name=object_world_refs_pb2.ObjectReferenceByName(
          object_name=door_cfg.printer_object_name
        )
      ),
      joint_name=CRANK_JOINT,
      joint_position=HANDLE_BAR_REST_Q_RAD,
    )
  )
  return bt.Task(
    action=solution.skills.ai.intrinsic.update_world(update=update),
    name="Set the handle's bar to its rest angle",
  )


def view_frames(
  config: AppConfig, root_t_printer: poses.Pose
) -> dict[str, poses.Pose]:
  """`view`, at the measured printer, and the outfeed's transit frame.

  The transit frame is `view` turned about the robot's base so that the tool
  faces the outfeed. With `unload.close_low_origin_position`, also the closing
  arc's low origin (`CLOSE_LOW_ORIGIN_FRAME`), at the measured printer.
  """
  unload = unload_config(config)
  view = poses.compose(
    root_t_printer,
    (unload.printer_t_view_position, unload.printer_t_view_quaternion),
  )
  frames = {config.frames.view_frame: view}
  if config.outfeed.transit_frame:
    frames[config.outfeed.transit_frame] = poses.compose(
      poses.yaw_pose(0.0, 0.0, 0.0, unload.outfeed_yaw_degrees), view
    )
  if unload.close_low_origin_position is not None:
    frames[CLOSE_LOW_ORIGIN_FRAME] = poses.compose(
      root_t_printer,
      (unload.close_low_origin_position, (0.0, 0.0, 0.0, 1.0)),
    )
  return frames


def written_frames(config: AppConfig) -> list[str]:
  """Every frame of the root object that these trees write.

  The trees only move frames (update_world cannot create one), so the cell
  creates these first, after the restore resets the world.
  """
  names = [config.frames.view_frame]
  if config.outfeed.transit_frame:
    names.append(config.outfeed.transit_frame)
  for spot in config.outfeed.spots:
    names += [spot.place_frame, spot.preplace_frame, spot.approach_frame]
  names += [LIFT_FRAME, RETRACT_FRAME]
  if unload_config(config).close_low_origin_position is not None:
    names.append(CLOSE_LOW_ORIGIN_FRAME)
  return names


def build_spawn_printer_tree(
  solution: Any, config: AppConfig, root_t_printer: poses.Pose
) -> bt.Node:
  """Creates the printer where it was measured, its door closed, and `view`.

  The frames must exist already (the caller creates missing ones).
  """
  unload = unload_config(config)
  door_cfg = config.door
  return bt.Sequence(
    name="Spawn the printer",
    children=[
      build_spawn_object_task(
        solution,
        asset_id=unload.printer_asset_id,
        object_name=door_cfg.printer_object_name,
        root_t_object=root_t_printer,
      ),
      build_set_belief_door_task(solution, door_cfg, 0.0),
      _set_crank(solution, door_cfg),
      *(
        _write_frame(solution, frame, pose)
        for frame, pose in view_frames(config, root_t_printer).items()
      ),
    ],
  )


def build_look_at_bed_tree(
  solution: Any, robot: Robot, config: AppConfig
) -> bt.Node:
  """Locates which known part stands on the bed, and where.

  From `view` first, then from each of `unload.bed_view_fallback_joints` in
  turn; a failed move stops the tree, as in the scan.
  """
  unload = unload_config(config)
  locate = solution.skills.ai.omts.locate_known_part
  ns = locate.omts.perception
  candidates = []
  for part in unload.parts:
    package, _, name = part.asset_id.rpartition(".")
    geometry: dict[str, Any] = (
      {"bundled_mesh": part.mesh}
      if part.mesh
      else {
        "box_size_m": vector3_pb2.Vector3(
          x=part.size_m[0], y=part.size_m[1], z=part.size_m[2]
        )
      }
    )
    candidates.append(
      ns.KnownPart(
        name=part.name,
        scene_object=id_pb2.Id(package=package, name=name),
        **geometry,
      )
    )
  moves: list[bt.Node] = [
    create_move_to_frame_task(
      robot,
      config.frames.view_frame,
      ROOT_OBJECT,
      motion_type="ANY",
      task_name="Bed: move to the view",
    )
  ]
  moves += [
    _joint_move(robot, joints, f"Bed: move to fallback view {index + 1}")
    for index, joints in enumerate(unload.bed_view_fallback_joints)
  ]
  detections: list[bt.Node] = []
  count = len(moves)
  for index in range(count):
    suffix = f"({index + 1}/{count})"
    action = locate(
      camera=solution.resources[config.door.camera_name],
      candidates=candidates,
      plane=ns.SupportPlane(
        reference=create_transform_node_ref(config.door.printer_object_name),
        reference_t_plane=pose_proto((unload.bed_centre, (0.0, 0.0, 0.0, 1.0))),
        half_extent_x_m=unload.bed_half_extents[0],
        half_extent_y_m=unload.bed_half_extents[1],
      ),
      min_score=unload.min_score,
      min_margin=unload.min_margin,
      min_coverage=unload.min_coverage,
      ignore_rows_from=int(unload.ignore_rows_from),
      return_value_key=PART_RESULT,
    )
    detections.append(
      bt.Sequence(
        name=f"Bed: settle and locate {suffix}",
        children=[
          create_dwell_task(
            unload.settle_seconds, task_name=f"Bed: settle {suffix}"
          ),
          bt.Task(action=action, name=f"Bed: locate the part {suffix}"),
        ],
      )
    )
  return _look_in_turn(
    moves,
    detections,
    "Bed",
    f"No known part was located from any of the {count} bed views",
  )


def part_grasp(
  config: AppConfig, part: UnloadPartConfig, root_t_part: poses.Pose
) -> grasp_math.CuboidGrasp:
  """The grasp ai.omts.plan_cuboid_grasp computes for the part (same rule).

  With a tilted grasp the rule does not depend on the tool's pose, so the host
  gets the same frames as the skill.
  """
  return grasp_math.cuboid_grasp(
    root_t_part[0],
    root_t_part[1],
    config.cycle.approach_offset_z,
    approach_tilt_degrees=config.grasp.approach_tilt_degrees,
    yaw_symmetry_degrees=part.yaw_symmetry_degrees,
  )


def exit_frames(
  config: AppConfig,
  part: UnloadPartConfig,
  root_t_part: poses.Pose,
  root_t_printer: poses.Pose,
) -> dict[str, poses.Pose]:
  """Where the held part goes after the grasp: up, then level out.

  Raises:
      ValueError: The grasp is not tilted (the rule would then depend on the
        tool's pose), or the printer's +y is not level enough to retract along.
  """
  unload = unload_config(config)
  if not config.grasp.approach_tilt_degrees:
    raise ValueError("the unload pick needs a tilted grasp")
  grasp = part_grasp(config, part, root_t_part)
  x, y, z = grasp.grasp_position
  lift = (x, y, z + unload.lift_m)
  out = poses.rotate(root_t_printer[1], (0.0, 1.0, 0.0))
  norm = math.hypot(out[0], out[1])
  if norm < 0.99:
    raise ValueError("the printer's +y is not level")
  step = (out[0] / norm * unload.retract_m, out[1] / norm * unload.retract_m)
  retract = (lift[0] + step[0], lift[1] + step[1], lift[2])
  return {
    LIFT_FRAME: (lift, grasp.orientation),
    RETRACT_FRAME: (retract, grasp.orientation),
  }


def build_pick_part_tree(
  solution: Any,
  robot: Robot,
  gripper: GripperInterface,
  config: AppConfig,
  part: UnloadPartConfig,
  root_t_part: poses.Pose,
  root_t_printer: poses.Pose,
  *,
  spot_index: int = 0,
) -> bt.Node:
  """Picks the located part, already spawned as PART_OBJECT, off the bed.

  The outfeed spot's frames are written first, for this part's height, so the
  place that follows sets it down on the ground and not above or into it; then
  the way out (`exit_frames`). After the grasp the part goes straight up and
  then level out of the printer, never back along the tool's axis.
  """
  unload = unload_config(config)
  config = part_config(config, part)
  out = exit_frames(config, part, root_t_part, root_t_printer)
  x, y = unload.outfeed_positions[spot_index]
  spot = config.outfeed.spots[spot_index]
  place, preplace, approach = outfeed.spot_frames(
    outfeed.Spot(x, y, unload.outfeed_yaw_degrees),
    config.grasp.approach_tilt_degrees,
    part.half_height_m,
  )
  # The root object stands in for the camera: the pose is in the root frame. No
  # scene object id, so the skill moves nothing.
  plan = solution.skills.ai.omts.plan_cuboid_grasp(
    camera_t_target=pose_proto(root_t_part),
    camera_name=ROOT_OBJECT,
    parent_object=ROOT_OBJECT,
    pregrasp_frame_name=config.frames.pregrasp_frame,
    grasp_frame_name=config.frames.grasp_frame,
    tool_object_name=config.robot.tool_object_name,
    tool_frame_name=config.robot.tool_frame_name,
    target_scene_object_id="",
    approach_offset_z=config.cycle.approach_offset_z,
    min_safe_z=config.vision.min_safe_z,
    publish_grasp_frames=True,
    approach_tilt_degrees=config.grasp.approach_tilt_degrees,
    yaw_symmetry_degrees=config.grasp.yaw_symmetry_degrees,
  )
  return bt.Sequence(
    name=f"Pick {part.name}",
    children=[
      _write_frame(solution, spot.place_frame, place),
      _write_frame(solution, spot.preplace_frame, preplace),
      _write_frame(solution, spot.approach_frame, approach),
      *(_write_frame(solution, frame, pose) for frame, pose in out.items()),
      bt.Task(action=plan, name=f"Plan the grasp of {part.name}"),
      *build_grasp_and_retract_tasks(
        robot, gripper, config, exit_frames=list(out)
      ),
    ],
  )


def build_find_handle_tree(
  solution: Any, robot: Robot, config: AppConfig
) -> bt.Node:
  """Looks for the open door's handle from each handle pose until it is found.

  As in the scan, a failed move stops the tree.
  """
  unload = unload_config(config)
  moves, detections = [], []
  count = len(unload.handle_look_joints)
  for index, joints in enumerate(unload.handle_look_joints):
    suffix = f"({index + 1}/{count})"
    moves.append(
      _joint_move(robot, joints, f"Handle: move to look pose {suffix}")
    )
    action = solution.skills.ai.omts.locate_door_handle(
      camera=solution.resources[config.door.camera_name],
      printer=create_transform_node_ref(config.door.printer_object_name),
      min_theta_deg=HANDLE_SEARCH_DEG[0],
      max_theta_deg=HANDLE_SEARCH_DEG[1],
      ignore_rows_from=int(unload.ignore_rows_from),
      return_value_key=HANDLE_RESULT,
    )
    detections.append(
      bt.Sequence(
        name=f"Handle: settle and locate {suffix}",
        children=[
          create_dwell_task(
            unload.settle_seconds, task_name=f"Handle: settle {suffix}"
          ),
          bt.Task(action=action, name=f"Handle: locate it {suffix}"),
        ],
      )
    )
  return _look_in_turn(
    moves,
    detections,
    "Handle",
    f"The door's handle was not found from any of the {count} look poses",
  )
