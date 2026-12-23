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

"""Robot adapter building vendor-neutral SBL motion and attachment tasks."""

from collections.abc import Sequence
from typing import Any

from intrinsic.manipulation.skills.force import move_to_contact_pb2
from intrinsic.math.proto import (
  point_pb2,
  pose_pb2,
  quaternion_pb2,
  vector3_pb2,
)
from intrinsic.motion_planning.proto.v1 import (
  geometric_constraints_pb2,
  motion_planning_limits_pb2,
)
from intrinsic.solutions import behavior_tree as bt
from intrinsic.world.proto import (
  collision_action_pb2,
  collision_settings_pb2,
  object_world_refs_pb2,
  object_world_updates_pb2,
)
from intrinsic.world.python import object_world_resources

from src.core.config import RobotConfig
from src.core.types import JointPosition
from src.utils.math_utils import (
  create_transform_node_ref,
  describe_motion_types,
  normalize_motion_types,
  object_exists_in_world,
)


def build_exclusion_collision_settings(
  solution: Any,
  excluded_collision_pairs: Sequence[tuple[str, str]] | None,
  *,
  require_excluded_objects: bool = False,
) -> collision_settings_pb2.CollisionSettings | None:
  """Builds CollisionSettings excluding the given pairs; checking stays on.

  Each name is an object, or "object/entity" to name one of its entities
  (links), for example "printer/crank_handle". Pairs whose objects are not
  in the world are skipped, or rejected with `require_excluded_objects`; a
  named entity must exist in its object, since a misspelled one would exclude
  nothing and hide a needed exclusion.

  Raises:
      ValueError: A malformed name, an entity its object does not have, or
        (with `require_excluded_objects`) an object not in the world.
  """
  if not excluded_collision_pairs:
    return None

  def split(name: str) -> tuple[str, str | None]:
    obj, sep, entity = name.partition("/")
    # "printer/" would silently widen the rule to the whole printer.
    if not obj or (sep and not entity) or "/" in entity:
      raise ValueError(
        f"Collision name '{name}' must be 'object' or 'object/entity'."
      )
    return obj, entity or None

  def check_entity(name: str) -> None:
    obj, entity = split(name)
    if entity is None:
      return
    # A world read, as object_exists_in_world; no skill runs here.
    entities = solution.world.get_object(obj).proto.entities
    names = {e.name for e in entities.values()}
    if entity not in names:
      raise ValueError(
        f"Collision name '{name}': object '{obj}' has no entity "
        f"'{entity}' (it has {sorted(names)})."
      )

  def reference(name: str) -> collision_settings_pb2.ObjectOrEntityReference:
    obj, entity = split(name)
    object_ref = object_world_refs_pb2.ObjectReference(
      by_name=object_world_refs_pb2.ObjectReferenceByName(object_name=obj)
    )
    if entity is None:
      return collision_settings_pb2.ObjectOrEntityReference(object=object_ref)
    return collision_settings_pb2.ObjectOrEntityReference(
      object_with_filter=object_world_refs_pb2.ObjectReferenceWithEntityFilter(
        reference=object_ref,
        entity_filter=object_world_refs_pb2.ObjectEntityFilter(
          entity_names=[entity]
        ),
      )
    )

  valid_pairs = [
    (left, right)
    for left, right in excluded_collision_pairs
    if object_exists_in_world(solution, split(left)[0])
    and object_exists_in_world(solution, split(right)[0])
  ]
  if require_excluded_objects:
    missing = sorted(
      {
        split(name)[0]
        for pair in excluded_collision_pairs
        for name in pair
        if not object_exists_in_world(solution, split(name)[0])
      }
    )
    if missing:
      raise ValueError(
        f"Collision exclusions name object(s) {missing} that are not in the"
        " belief world; the motion would lack an exclusion it needs."
      )
  if not valid_pairs:
    return None
  for pair in valid_pairs:
    for name in pair:
      check_entity(name)
  collision_rules = [
    collision_settings_pb2.CollisionSettings.CollisionRule(
      left=[reference(left)],
      right=[reference(right)],
      collision_action=collision_action_pb2.CollisionAction(
        is_excluded=True,
      ),
    )
    for left, right in valid_pairs
  ]
  return collision_settings_pb2.CollisionSettings(
    disable_collision_checking=False,
    collision_rules=collision_rules,
  )


class Robot:
  """Robot arm adapter targeting Intrinsic SBL skills.

  The wrapped skills (`move_robot`, `move_to_contact`, `attach_object_to_robot`,
  `detach_object`, `update_world`) are vendor-neutral and bind to any
  ICON-controlled arm, so a single implementation serves UR, KUKA, FANUC, etc.
  Robot-specific details (kinematics, named joint configurations, tool frames)
  come from the world and `RobotConfig`.
  """

  def __init__(
    self,
    solution: Any,
    config: RobotConfig,
    *,
    require_excluded_objects: bool = False,
  ) -> None:
    """Initializes the robot adapter with collision checking enabled.

    Args:
        solution: Connected SBL deployment instance (from deployments.connect).
        config: Scoped RobotConfig defining arm part and tool frame names.
        require_excluded_objects: Raise when a collision exclusion names an
          object that is not in the belief world. By default such a pair is
          skipped, so a cell can list optional objects; but a tree built
          before its object exists then silently lacks the exclusion.
    """
    self._solution = solution
    self._require_excluded_objects = require_excluded_objects
    self._arm_part_name = config.arm_part_name
    self._tool_object_name = config.tool_object_name
    self._tool_frame_name = config.tool_frame_name
    self._move_robot_skill = solution.skills.ai.intrinsic.move_robot
    self._move_to_contact_skill = solution.skills.ai.intrinsic.move_to_contact
    self._ignore_is_settled = config.ignore_is_settled
    self._speed_scale = config.speed_scale
    self._sync_joints = config.sync_joints
    # The arm's application limits times the scale, read from the world on
    # first use (only when the scale is below 1).
    self._scaled_limits: motion_planning_limits_pb2.JointLimitsUpdate | None = (
      None
    )

  def build_sync_joints_task(self, name: str | None = None) -> bt.Node | None:
    """Sets the belief world's joints to what ICON senses
    (`ai.omts.sync_joints_from_icon`, `robot.sync_joints`); None when the
    config has no `sync_joints`. Commands nothing."""
    sync = self._sync_joints
    if sync is None:
      return None
    action = self._solution.skills.ai.omts.sync_joints_from_icon(
      icon=self._solution.resources[sync.icon_resource_name],
      parts=[
        {"icon_part": part, "world_object": obj} for part, obj in sync.parts
      ],
    )
    objects = ", ".join(obj for _, obj in sync.parts)
    return bt.Task(
      action=action, name=name or f"0. Sync World Joints from ICON ({objects})"
    )

  @property
  def arm_part(self) -> Any:
    """Retrieves the robot arm part from the solution world."""
    return getattr(self._solution.world, self._arm_part_name)

  @property
  def tool_frame_reference(
    self,
  ) -> object_world_refs_pb2.TransformNodeReference:
    """Constructs the moving tool frame reference (gripper TCP)."""
    return create_transform_node_ref(
      self._tool_object_name, self._tool_frame_name
    )

  def _motion_type_enum(self, motion_type: str) -> Any:
    """Maps a motion type string to MotionSegment.MotionType enum."""
    motion_proto = (
      self._move_robot_skill.intrinsic_proto.skills.MotionSegment.MotionType
    )
    return {
      "LINEAR": motion_proto.LINEAR,
      "JOINT": motion_proto.JOINT,
    }.get(motion_type.upper(), motion_proto.ANY)

  def scaled_joint_limits(
    self,
  ) -> motion_planning_limits_pb2.JointLimitsUpdate | None:
    """The arm's application velocity and acceleration limits times
    `RobotConfig.speed_scale`, or None at scale 1 (the limits as they are).

    Read once from the belief world's arm. Position and jerk limits are left
    to the arm's own: a lower velocity and acceleration slow every move.
    """
    if self._speed_scale >= 1.0:
      return None
    if self._scaled_limits is None:
      limits = self.arm_part.joint_application_limits
      update = motion_planning_limits_pb2.JointLimitsUpdate()
      for field in ("max_velocity", "max_acceleration"):
        values = list(getattr(limits, field).values)
        if not values:
          raise ValueError(
            f"The arm '{self._arm_part_name}' has no application {field}"
            " limits to scale."
          )
        getattr(update, field).values[:] = [
          v * self._speed_scale for v in values
        ]
      self._scaled_limits = update
    return self._scaled_limits

  def _motion_segment(self, **kwargs: Any) -> Any:
    """A move_robot MotionSegment of `kwargs`, at the configured speed."""
    limits = self.scaled_joint_limits()
    if limits is not None:
      kwargs["joint_limits"] = limits
    return self._move_robot_skill.intrinsic_proto.skills.MotionSegment(**kwargs)

  def _move_robot(self, motion_segments: list[Any], **kwargs: Any) -> Any:
    """Builds a move_robot skill action for the given segments; `kwargs` are
    more move_robot parameters (e.g. `curve_parameters`)."""
    if self._ignore_is_settled:
      kwargs["execution_parameters"] = (
        self._move_robot_skill.intrinsic_proto.skills.ExecutionParameters(
          ignore_is_settled_condition=True
        )
      )
    return self._move_robot_skill(
      motion_segments=motion_segments,
      arm_part=self.arm_part,
      **kwargs,
    )

  def build_move_joint_task(
    self,
    joint_target: str | JointPosition | Sequence[float] | Any,
    name: str | None = None,
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    motion_type: str = "JOINT",
  ) -> bt.Node:
    """Builds an SBL move_robot joint motion task.

    motion_type JOINT (the default) is one straight path in joint space,
    collision checked but never routed around anything; ANY lets the planner
    search a collision-free path when the straight one is blocked.
    """
    if isinstance(joint_target, str):
      task_name = name or f"Move to {joint_target}"
      target_pos = getattr(self.arm_part.joint_configurations, joint_target)
    elif isinstance(joint_target, JointPosition):
      task_name = name or f"Move to JointPosition {joint_target.to_list()}"
      # The skill's JointVec field converts only the SDK's JointConfiguration,
      # not a plain list.
      target_pos = object_world_resources.JointConfiguration(
        joint_target.to_list()
      )
    elif isinstance(joint_target, Sequence):
      values = [float(v) for v in joint_target]
      task_name = name or f"Move to Joint {values}"
      target_pos = object_world_resources.JointConfiguration(values)
    else:
      task_name = name or "Move Joint"
      target_pos = joint_target

    segment_kwargs: dict[str, Any] = {
      "joint_position": target_pos,
      "motion_type": self._motion_type_enum(motion_type),
    }
    collision_settings = self._build_collision_settings(
      excluded_collision_pairs
    )
    if collision_settings is not None:
      segment_kwargs["collision_settings"] = collision_settings
    motion_segment = self._motion_segment(**segment_kwargs)
    skill_action = self._move_robot([motion_segment])
    return bt.Task(action=skill_action, name=task_name)

  def build_move_to_joint_position_task(
    self,
    joint_position: JointPosition,
    name: str | None = None,
  ) -> bt.Node:
    """Builds a behavior tree task to move the robot arm to an explicit JointPosition."""
    return self.build_move_joint_task(
      joint_target=joint_position,
      name=name,
    )

  def build_move_cartesian_task(
    self,
    target_frame_name: str | None,
    target_object_name: str,
    motion_type: str,
    allow_tool_z_rotation: bool = False,
    cone_opening_half_angle: float = 0.0,
    moving_frame_offset: tuple[float, float, float] | None = None,
    target_frame_offset: (
      tuple[tuple[float, float, float], tuple[float, float, float, float]]
      | None
    ) = None,
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
  ) -> bt.Node:
    """Builds an SBL move_robot Cartesian motion task aligning tool to target frame or object."""
    target_desc = (
      f"{target_object_name}/{target_frame_name}"
      if target_frame_name
      else target_object_name
    )
    task_name = name or f"Move to {target_desc} ({motion_type})"
    target_node_ref = create_transform_node_ref(
      target_object_name, target_frame_name
    )
    motion_type_enum = self._motion_type_enum(motion_type)

    if allow_tool_z_rotation:
      pos_equality = geometric_constraints_pb2.PositionEquality(
        moving_frame=self.tool_frame_reference,
        target_frame=target_node_ref,
      )
      if moving_frame_offset is not None:
        pos_equality.moving_frame_offset.CopyFrom(
          point_pb2.Point(
            x=moving_frame_offset[0],
            y=moving_frame_offset[1],
            z=moving_frame_offset[2],
          )
        )
      if target_frame_offset is not None:
        pos, _ = target_frame_offset
        pos_equality.target_frame_offset.CopyFrom(
          point_pb2.Point(x=pos[0], y=pos[1], z=pos[2])
        )

      rot_cone_target_frame = create_transform_node_ref("root")
      rot_cone = geometric_constraints_pb2.RotationCone(
        moving_frame=self.tool_frame_reference,
        target_frame=rot_cone_target_frame,
        moving_axis=vector3_pb2.Vector3(x=0.0, y=0.0, z=1.0),
        target_axis=vector3_pb2.Vector3(x=0.0, y=0.0, z=-1.0),
        cone_opening_half_angle=cone_opening_half_angle,
      )
      constraint_intersection = (
        geometric_constraints_pb2.ConstraintIntersection(
          constraints=[
            geometric_constraints_pb2.GeometricConstraint(
              position_equality=pos_equality
            ),
            geometric_constraints_pb2.GeometricConstraint(
              rotation_cone=rot_cone
            ),
          ]
        )
      )
      segment_kwargs: dict[str, Any] = {
        "constraint_intersection": constraint_intersection,
        "motion_type": motion_type_enum,
      }
    else:
      cartesian_pose = geometric_constraints_pb2.PoseEquality(
        moving_frame=self.tool_frame_reference,
        target_frame=target_node_ref,
      )
      if target_frame_offset is not None:
        pos, quat = target_frame_offset
        cartesian_pose.target_frame_offset.CopyFrom(
          pose_pb2.Pose(
            position=point_pb2.Point(x=pos[0], y=pos[1], z=pos[2]),
            orientation=quaternion_pb2.Quaternion(
              x=quat[0], y=quat[1], z=quat[2], w=quat[3]
            ),
          )
        )
      segment_kwargs = {
        "cartesian_pose": cartesian_pose,
        "motion_type": motion_type_enum,
      }

    collision_settings = self._build_collision_settings(
      excluded_collision_pairs
    )
    if collision_settings is not None:
      segment_kwargs["collision_settings"] = collision_settings

    motion_segment = self._motion_segment(**segment_kwargs)

    skill_action = self._move_robot([motion_segment])
    return bt.Task(action=skill_action, name=task_name)

  def _build_collision_settings(
    self,
    excluded_collision_pairs: Sequence[tuple[str, str]] | None,
  ) -> collision_settings_pb2.CollisionSettings | None:
    """Builds scoped CollisionSettings for valid world object pairs (see
    `build_exclusion_collision_settings`; with `require_excluded_objects`,
    pairs whose objects are not in the world are rejected, not skipped)."""
    return build_exclusion_collision_settings(
      self._solution,
      excluded_collision_pairs,
      require_excluded_objects=self._require_excluded_objects,
    )

  def build_move_blended_cartesian_task(
    self,
    target_frames: Sequence[tuple[str, str]],
    motion_type: str | Sequence[str] = "ANY",
    target_frame_offset: (
      tuple[tuple[float, float, float], tuple[float, float, float, float]]
      | None
    ) = None,
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
    corner_rounding: tuple[float, float] | None = None,
    joint_tightness_rad: float | None = None,
    target_frame_offsets: (
      Sequence[
        tuple[tuple[float, float, float], tuple[float, float, float, float]]
        | None
      ]
      | None
    ) = None,
  ) -> bt.Node:
    """Builds an SBL move_robot task for a blended multi-frame trajectory.

    One move_robot call, one trajectory through all frames. corner_rounding is
    (translation m, rotation rad) of the Cartesian blend around each
    waypoint corner (linear segments); joint_tightness_rad is the joint blend's
    tightness (joint segments). Without either, the planner's defaults apply.
    target_frame_offset offsets the last frame; target_frame_offsets (one
    entry per frame, None for none) offsets any of them, each in its own
    frame. Give one or the other.
    """
    if not target_frames:
      raise ValueError("target_frames must contain at least one target frame.")
    if target_frame_offsets is None:
      offsets = [None] * (len(target_frames) - 1) + [target_frame_offset]
    elif target_frame_offset is not None:
      raise ValueError(
        "Give target_frame_offset or target_frame_offsets, not both."
      )
    elif len(target_frame_offsets) != len(target_frames):
      raise ValueError(
        f"target_frame_offsets has {len(target_frame_offsets)} entries for"
        f" {len(target_frames)} target frames."
      )
    else:
      offsets = list(target_frame_offsets)

    motion_types = normalize_motion_types(motion_type, len(target_frames))
    path_desc = " -> ".join(f"{obj}/{frame}" for obj, frame in target_frames)
    modes_desc = describe_motion_types(motion_types)
    task_name = name or f"Blended Move through {path_desc} ({modes_desc})"

    collision_settings = self._build_collision_settings(
      excluded_collision_pairs
    )

    motion_segments = []
    for (obj_name, frame_name), segment_type, offset in zip(
      target_frames, motion_types, offsets, strict=True
    ):
      target_node_ref = create_transform_node_ref(obj_name, frame_name)
      cartesian_pose = geometric_constraints_pb2.PoseEquality(
        moving_frame=self.tool_frame_reference,
        target_frame=target_node_ref,
      )
      if offset is not None:
        pos, quat = offset
        cartesian_pose.target_frame_offset.CopyFrom(
          pose_pb2.Pose(
            position=point_pb2.Point(x=pos[0], y=pos[1], z=pos[2]),
            orientation=quaternion_pb2.Quaternion(
              x=quat[0], y=quat[1], z=quat[2], w=quat[3]
            ),
          )
        )
      segment_kwargs: dict[str, Any] = {
        "cartesian_pose": cartesian_pose,
        "motion_type": self._motion_type_enum(segment_type),
      }
      if collision_settings is not None:
        segment_kwargs["collision_settings"] = collision_settings
      motion_segments.append(self._motion_segment(**segment_kwargs))

    skill_kwargs: dict[str, Any] = {}
    if corner_rounding is not None or joint_tightness_rad is not None:
      ns = self._move_robot_skill.intrinsic_proto.motion_planning.v1
      params_kwargs: dict[str, Any] = {}
      if corner_rounding is not None:
        params_kwargs["cartesian_blending"] = ns.CartesianBlendingParameters(
          translation_corner_rounding=corner_rounding[0],
          rotational_corner_rounding=corner_rounding[1],
        )
      if joint_tightness_rad is not None:
        params_kwargs["joint_blending"] = ns.JointBlendingParameters(
          desired_tightness_rad=joint_tightness_rad
        )
      params = ns.BlendingParameters(**params_kwargs)
      skill_kwargs["curve_parameters"] = params
    skill_action = self._move_robot(motion_segments, **skill_kwargs)
    return bt.Task(action=skill_action, name=task_name)

  def build_preplan_task(
    self, move_task: bt.Node | Sequence[bt.Node], name: str | None = None
  ) -> bt.Node:
    """Builds an `ai.intrinsic.preplan_motion` task for move_robot tasks.

    It plans `move_task`'s motion with the same parameters and moves
    nothing. Given several move tasks, it plans them in order, each from
    where the one before ends (preplan_motion's ordered list of calls).
    move_robot itself plans and executes in one call, so its
    failure cannot tell the two apart. The preplan is a close proxy for
    move_robot's own plan, not an exact one: it plans in a copy of the
    belief world from the arm's belief joint positions, while move_robot
    plans from ICON's last commanded position with the limits it reloads
    from ICON, so the two can disagree. As a Branch condition, any failure
    of the preplan (an unreachable planner, a failed world copy) counts as
    "cannot be planned", not only a motion without a plan.

    Given a sequence, it plans the tasks in order, each from where the one
    before it ends, as they would run: a pick's approach, the attach of the
    part, and the lift with the part in the gripper. Besides moves, a
    sequence may hold `attach_object_to_robot` tasks.

    Args:
        move_task: A task built by this adapter's move builders, or a
          sequence of them and of its attach tasks.
        name: Task name.

    Raises:
        ValueError: A task that is neither a move_robot nor an
          attach_object_to_robot call with plain parameters (blackboard
          assignments would be lost).
    """
    tasks = [move_task] if isinstance(move_task, bt.Node) else list(move_task)
    if not tasks:
      raise ValueError("build_preplan_task needs at least one task.")
    preplan = self._solution.skills.ai.intrinsic.preplan_motion
    skills_ns = preplan.intrinsic_proto.skills
    # The oneof field of PreplanMotionSkillCall for each skill, and its
    # parameters' SBL wrapper class, as in preplan_motion's descriptors.
    fields = {
      "ai.intrinsic.move_robot": ("move_robot", skills_ns.MoveRobotParams),
      "ai.intrinsic.attach_object_to_robot": (
        "attach_object_to_robot",
        skills_ns.AttachObjectToRobotParams,
      ),
    }
    calls = []
    for task in tasks:
      call = task.proto.task.call_behavior
      if call.skill_id not in fields or call.assignments:
        raise ValueError(
          "build_preplan_task needs a move_robot task (or an "
          "attach_object_to_robot task in a sequence) without blackboard "
          f"assignments, got '{call.skill_id}' ({task.name})."
        )
      field, wrapper = fields[call.skill_id]
      params = wrapper.wrapped_type()
      if not call.parameters.Unpack(params):
        raise ValueError(
          f"Cannot read {call.skill_id} parameters of type "
          f"{call.parameters.TypeName()}."
        )
      calls.append(skills_ns.PreplanMotionSkillCall(**{field: params}))
    action = preplan(skills=calls)
    first = tasks[0].name if len(tasks) == 1 else f"{len(tasks)} moves"
    return bt.Task(action=action, name=name or f"Plan {first}")

  def build_move_relative_cartesian_task(
    self,
    translation: tuple[float, float, float],
    motion_type: str = "LINEAR",
    excluded_collision_pairs: Sequence[tuple[str, str]] | None = None,
    name: str | None = None,
    reference_object: str | None = None,
  ) -> bt.Node:
    """Builds a relative Cartesian motion task using RelativePoseEquality.

    The translation is along the tool frame's axes at the start of the motion,
    or, with `reference_object`, along that world object's axes (e.g. `root`
    for straight up whatever the tool's orientation).
    """
    task_name = (
      name
      or f"Move relative ({translation[0]:.3f}, {translation[1]:.3f}, {translation[2]:.3f}) [{motion_type}]"
    )

    relative_cartesian_pose = geometric_constraints_pb2.RelativePoseEquality(
      moving_frame=self.tool_frame_reference,
      relative_pose=pose_pb2.Pose(
        position=point_pb2.Point(
          x=translation[0], y=translation[1], z=translation[2]
        ),
        orientation=quaternion_pb2.Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
      ),
    )
    if reference_object is not None:
      relative_cartesian_pose.reference_frame.CopyFrom(
        create_transform_node_ref(reference_object)
      )
    segment_kwargs: dict[str, Any] = {
      "relative_cartesian_pose": relative_cartesian_pose,
      "motion_type": self._motion_type_enum(motion_type),
    }
    collision_settings = self._build_collision_settings(
      excluded_collision_pairs
    )
    if collision_settings is not None:
      segment_kwargs["collision_settings"] = collision_settings

    motion_segment = self._motion_segment(**segment_kwargs)

    skill_action = self._move_robot([motion_segment])
    return bt.Task(action=skill_action, name=task_name)

  def build_move_to_contact_task(
    self,
    direction: tuple[float, float, float],
    contact_force_newtons: float,
    timeout_seconds: float,
    name: str | None = None,
  ) -> bt.Node:
    """Builds an SBL move_to_contact compliance task."""
    task_name = name or "Compliant Move to Contact"

    fixed_vector = move_to_contact_pb2.FixedVector(
      direction=vector3_pb2.Vector3(
        x=direction[0], y=direction[1], z=direction[2]
      )
    )

    skill_action = self._move_to_contact_skill(
      tool=self.tool_frame_reference,
      fixed_vector=fixed_vector,
      contact_force=float(contact_force_newtons),
      timeout_sec=float(timeout_seconds),
    )
    return bt.Task(action=skill_action, name=task_name)

  def build_attach_object_task(
    self,
    object_name: str,
    name: str | None = None,
  ) -> bt.Node:
    """Builds an SBL attach_object_to_robot task to attach an object to the gripper."""
    task_name = name or f"Attach {object_name} to {self._tool_object_name}"
    attach_skill = self._solution.skills.ai.intrinsic.attach_object_to_robot
    # attach_object_to_robot parents the object to the reference's unique final
    # entity. A multi-finger gripper has none, so pass the robot instead: the
    # object is attached to its tool flange.
    gripper_ref = object_world_refs_pb2.ObjectReference(
      by_name=object_world_refs_pb2.ObjectReferenceByName(
        object_name=self._arm_part_name
      )
    )
    object_ref = object_world_refs_pb2.ObjectReference(
      by_name=object_world_refs_pb2.ObjectReferenceByName(
        object_name=object_name
      )
    )
    action = attach_skill(
      gripper_entity=gripper_ref,
      object_entity=object_ref,
    )
    return bt.Task(action=action, name=task_name)

  def build_detach_object_task(
    self,
    object_name: str,
    name: str | None = None,
  ) -> bt.Node:
    """Builds an SBL detach_object task to detach an object from the gripper."""
    task_name = name or f"Detach {object_name} from {self._tool_object_name}"
    detach_skill = self._solution.skills.ai.intrinsic.detach_object
    # Must match the object passed to attach_object_to_robot (the robot).
    gripper_ref = object_world_refs_pb2.ObjectReference(
      by_name=object_world_refs_pb2.ObjectReferenceByName(
        object_name=self._arm_part_name
      )
    )
    object_ref = object_world_refs_pb2.ObjectReference(
      by_name=object_world_refs_pb2.ObjectReferenceByName(
        object_name=object_name
      )
    )
    action = detach_skill(
      gripper_entity=gripper_ref,
      object_entity=object_ref,
    )
    return bt.Task(action=action, name=task_name)

  def build_place_object_at_frame_task(
    self,
    object_name: str,
    frame_name: str,
    parent_object: str = "root",
    name: str | None = None,
  ) -> bt.Node:
    """Builds an update_world task placing an object exactly on a frame.

    After a detach, the belief world keeps the pose captured at attach time,
    which drifts slightly from where the part physically lands. Snapping the
    object onto its nominal rest frame keeps repeated cycles from accumulating
    that drift.
    """
    task_name = name or f"Place {object_name} at {parent_object}/{frame_name}"
    update_world_skill = self._solution.skills.ai.intrinsic.update_world
    object_ref = create_transform_node_ref(object_name)
    update = object_world_updates_pb2.ObjectWorldUpdate(
      update_transform=object_world_updates_pb2.UpdateTransformRequest(
        node_a=create_transform_node_ref(parent_object, frame_name),
        node_b=object_ref,
        node_to_update=object_ref,
        a_t_b=pose_pb2.Pose(orientation=quaternion_pb2.Quaternion(w=1.0)),
      )
    )
    return bt.Task(action=update_world_skill(update=update), name=task_name)
