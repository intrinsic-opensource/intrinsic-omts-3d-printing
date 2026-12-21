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

"""Skill: the grasp and pre-grasp frames for an estimated cuboid.

Step C2 (research/CLUSTER_NATIVE_HANDOFF.md). The rule is
`src/core/grasp_math.py`, which replaces the `bt.PythonScript` of
`src/utils/dynamic_frame_calculator.py`: this skill reads the camera and tool
poses from the belief world, composes the estimate into the parent frame, moves
the part's world object there, checks the minimum height, and publishes the
frames. It changes the belief world only. Its preview records the same
changes (the part's move and the two frames) as world updates, so a preview of
the following motions finds the frames.
"""

import logging
import math

from intrinsic.math.python import data_types
from intrinsic.math.python import proto_conversion as math_proto_conversion
from intrinsic.skills.proto import footprint_pb2
from intrinsic.skills.python import skill_interface
from intrinsic.world.proto import (
  object_world_refs_pb2,
  object_world_updates_pb2,
)

from skills.grasp import plan_cuboid_grasp_pb2 as pb
from src.core import grasp_math

INVALID_INPUT = 2101
MISSING_WORLD_ENTITY = 2102
TARGET_TOO_LOW = 2103
TARGET_REFUSED = 2104


def _optional(params, field, default):
  return getattr(params, field) if params.HasField(field) else default


def _require(params, *names: str) -> None:
  missing = [name for name in names if not getattr(params, name)]
  if missing:
    raise skill_interface.SkillError(
      INVALID_INPUT, f"Missing parameter(s): {', '.join(missing)}"
    )


def _node(owner, name: str, what: str):
  """A child of a world or an object, by attribute as the script did; a clear
  error if it is not there."""
  try:
    return getattr(owner, name)
  except AttributeError as exc:
    raise skill_interface.SkillError(
      MISSING_WORLD_ENTITY, f"{what} '{name}' is not in the world"
    ) from exc


def _point(params, field: str) -> grasp_math.Vec3 | None:
  if not params.HasField(field):
    return None
  point = getattr(params, field)
  values = (float(point.x), float(point.y), float(point.z))
  if not all(math.isfinite(v) for v in values):
    raise skill_interface.SkillError(INVALID_INPUT, f"{field} must be finite")
  return values


def _positive(params, field: str) -> float | None:
  value = _optional(params, field, None)
  if value is not None and not (math.isfinite(value) and value > 0.0):
    raise skill_interface.SkillError(
      INVALID_INPUT, f"{field} must be a positive number"
    )
  return value


def _limits(params, world, parent) -> grasp_math.TargetLimits:
  """The target limits the parameters set; all off if none."""
  low = _point(params, "workspace_min")
  high = _point(params, "workspace_max")
  if (low is None) != (high is None):
    raise skill_interface.SkillError(
      INVALID_INPUT, "workspace_min and workspace_max go together"
    )
  if low is not None and any(a > b for a, b in zip(low, high, strict=True)):
    raise skill_interface.SkillError(
      INVALID_INPUT, "workspace_min must not exceed workspace_max"
    )
  max_tilt = _optional(params, "max_tilt_degrees", None)
  if max_tilt is not None and not (
    math.isfinite(max_tilt) and 0.0 <= max_tilt <= 90.0
  ):
    raise skill_interface.SkillError(
      INVALID_INPUT, "max_tilt_degrees must be in [0, 90]"
    )
  origin = (0.0, 0.0, 0.0)
  if params.reach_origin_object:
    node = _node(world, params.reach_origin_object, "Reach origin object")
    origin = tuple(
      float(v) for v in world.get_transform(parent, node).translation
    )
  return grasp_math.TargetLimits(
    workspace_min=low,
    workspace_max=high,
    reach_origin=origin,
    max_reach_m=_positive(params, "max_reach_m"),
    max_tilt_degrees=max_tilt,
  )


def _quat(pose: data_types.Pose3) -> grasp_math.Quat:
  q = pose.rotation.quaternion
  return (float(q.x), float(q.y), float(q.z), float(q.w))


def _pose(position, orientation) -> data_types.Pose3:
  return data_types.Pose3(
    data_types.Rotation3(data_types.Quaternion(list(orientation))),
    list(position),
  )


class PlanCuboidGrasp(skill_interface.Skill):
  def get_footprint(self, request, context) -> footprint_pb2.Footprint:
    # It moves a world object and frames, which `update_world` also reserves by
    # locking the world when it cannot name them (executive error 18201 if it
    # runs in a `bt.Parallel`).
    return footprint_pb2.Footprint(lock_the_universe=True)

  def preview(self, request, context) -> pb.PlanCuboidGraspResult:
    """The result, with the belief-world changes recorded, not made."""
    result, writes = self._plan(request.params, context.object_world)
    for write in writes:
      context.record_world_update(
        _world_update(request.params.parent_object, write),
        elapsed=0.0,
        duration=0.0,
      )
    return result

  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.PlanCuboidGraspParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.PlanCuboidGraspResult:
    world = context.object_world
    result, writes = self._plan(request.params, world)
    parent = _node(world, request.params.parent_object, "Parent object")
    for kind, node, name, pose in writes:
      if kind == "move":
        world.update_transform(
          node_a=parent, node_b=node, a_t_b=pose, node_to_update=node
        )
      elif kind == "frame_update":
        world.update_transform(
          node_a=parent, node_b=parent.get_frame(name), a_t_b=pose
        )
      else:
        world.create_frame(frame_name=name, parent=parent, parent_t_frame=pose)
    return result

  def _plan(self, params, world) -> tuple[pb.PlanCuboidGraspResult, list]:
    """Checks the inputs and computes the result and the belief-world writes:
    (kind, node, frame name, pose in the parent), kind `move` (the part),
    `frame_update` or `frame_create`."""
    writes = []
    _require(
      params,
      "camera_name",
      "parent_object",
      "pregrasp_frame_name",
      "grasp_frame_name",
      "tool_object_name",
      "tool_frame_name",
    )
    if not params.HasField("camera_t_target"):
      raise skill_interface.SkillError(
        INVALID_INPUT, "camera_t_target is unset"
      )
    tilt = _optional(params, "approach_tilt_degrees", 0.0)
    symmetry = _optional(params, "yaw_symmetry_degrees", 180.0)
    if not 0.0 <= tilt < 90.0:
      raise skill_interface.SkillError(
        INVALID_INPUT, "approach_tilt_degrees must be in [0, 90)"
      )
    if symmetry not in (90.0, 180.0):
      raise skill_interface.SkillError(
        INVALID_INPUT, "yaw_symmetry_degrees must be 90 or 180"
      )
    # NaN passes any `<` or `>` check, so reject non-finite numbers first.
    if not math.isfinite(params.approach_offset_z) or (
      params.approach_offset_z < 0.0
    ):
      raise skill_interface.SkillError(
        INVALID_INPUT, "approach_offset_z must be a number, not negative"
      )
    if not math.isfinite(params.min_safe_z):
      raise skill_interface.SkillError(
        INVALID_INPUT, "min_safe_z must be a number"
      )

    parent = _node(world, params.parent_object, "Parent object")
    camera = _node(world, params.camera_name, "Camera object")
    sensor = getattr(camera, "sensor", camera)

    # The estimate is in the camera's frame; the world gives where that is.
    parent_t_camera = world.get_transform(parent, sensor)
    try:
      camera_t_target = math_proto_conversion.pose_from_proto(
        params.camera_t_target
      )
    except ValueError as exc:  # for example a NaN position
      raise skill_interface.SkillError(
        INVALID_INPUT, f"camera_t_target is not a valid pose: {exc}"
      ) from exc
    parent_t_target = (
      parent_t_camera * camera_t_target
      if parent_t_camera is not None
      else camera_t_target
    )
    position = tuple(float(v) for v in parent_t_target.translation)
    if not all(math.isfinite(v) for v in (*position, *_quat(parent_t_target))):
      raise skill_interface.SkillError(
        INVALID_INPUT, "camera_t_target (or the camera's pose) is not finite"
      )
    if position[2] < params.min_safe_z:
      raise skill_interface.SkillError(
        TARGET_TOO_LOW,
        f"The part's height {position[2]:.4f} m is below the minimum safe "
        f"height {params.min_safe_z:.4f} m",
      )
    violations = grasp_math.target_violations(
      position, _quat(parent_t_target), _limits(params, world, parent)
    )
    if violations:
      raise skill_interface.SkillError(
        TARGET_REFUSED,
        f"The part at ({position[0]:.3f}, {position[1]:.3f}, "
        f"{position[2]:.3f}) m is refused: " + "; ".join(violations),
      )

    if params.target_scene_object_id:
      target = self._find_target(world, params.target_scene_object_id)
      if target is not None:
        writes.append(("move", target, target.name, parent_t_target))

    result = pb.PlanCuboidGraspResult(
      parent_t_target=math_proto_conversion.pose_to_proto(parent_t_target)
    )
    if not _optional(params, "publish_grasp_frames", True):
      return result, writes

    tool = getattr(
      getattr(world, params.tool_object_name, None),
      params.tool_frame_name,
      None,
    )
    parent_t_tool = (
      world.get_transform(parent, tool) if tool is not None else None
    )
    grasp = grasp_math.cuboid_grasp(
      position,
      _quat(parent_t_target),
      params.approach_offset_z,
      tool_orientation=_quat(parent_t_tool)
      if parent_t_tool is not None
      else None,
      approach_tilt_degrees=tilt,
      yaw_symmetry_degrees=symmetry,
    )
    for name, pose in (
      (
        params.pregrasp_frame_name,
        _pose(grasp.pregrasp_position, grasp.orientation),
      ),
      (params.grasp_frame_name, _pose(grasp.grasp_position, grasp.orientation)),
    ):
      kind = "frame_update" if name in parent.frame_names else "frame_create"
      writes.append((kind, None, name, pose))
    result.parent_t_grasp.CopyFrom(
      math_proto_conversion.pose_to_proto(
        _pose(grasp.grasp_position, grasp.orientation)
      )
    )
    result.parent_t_pregrasp.CopyFrom(
      math_proto_conversion.pose_to_proto(
        _pose(grasp.pregrasp_position, grasp.orientation)
      )
    )
    logging.info(
      "Grasp for the part at %s: tilt %.0f deg, grasp %s",
      position,
      tilt,
      grasp.grasp_position,
    )
    return result, writes

  @staticmethod
  def _find_target(world, target_id: str):
    """The part's world object, by id or name. A missing object is skipped, as
    the script did: it is only a stand-in for the part."""
    target = getattr(world, target_id, None) or getattr(
      world, target_id.split(".")[-1], None
    )
    if target is None:
      logging.warning("No world object %s to move to the part", target_id)
    return target


def _by_name(object_name: str, frame_name: str | None = None):
  """A transform node reference by name: an object, or a frame of it."""
  if frame_name is None:
    by_name = object_world_refs_pb2.TransformNodeReferenceByName(
      object=object_world_refs_pb2.ObjectReferenceByName(
        object_name=object_name
      )
    )
  else:
    by_name = object_world_refs_pb2.TransformNodeReferenceByName(
      frame=object_world_refs_pb2.FrameReferenceByName(
        object_name=object_name, frame_name=frame_name
      )
    )
  return object_world_refs_pb2.TransformNodeReference(by_name=by_name)


def _world_update(parent_name: str, write):
  """A belief-world write of `_plan` as an ObjectWorldUpdate, for a preview."""
  kind, _, name, pose = write
  pose_proto = math_proto_conversion.pose_to_proto(pose)
  if kind == "frame_create":
    return object_world_updates_pb2.ObjectWorldUpdate(
      create_frame=object_world_updates_pb2.CreateFrameRequest(
        new_frame_name=name,
        parent_t_new_frame=pose_proto,
        parent_object_with_filter=object_world_refs_pb2.ObjectReferenceWithEntityFilter(
          reference=object_world_refs_pb2.ObjectReference(
            by_name=object_world_refs_pb2.ObjectReferenceByName(
              object_name=parent_name
            )
          )
        ),
      )
    )
  node_b = _by_name(name) if kind == "move" else _by_name(parent_name, name)
  return object_world_updates_pb2.ObjectWorldUpdate(
    update_transform=object_world_updates_pb2.UpdateTransformRequest(
      node_a=_by_name(parent_name),
      node_b=node_b,
      node_to_update=node_b,
      a_t_b=pose_proto,
    )
  )
