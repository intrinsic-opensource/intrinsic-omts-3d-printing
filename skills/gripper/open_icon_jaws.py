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

"""Skill: open jaws that are a part of an ICON module, from ICON's setpoint.

`ai.intrinsic.move_gripper_joints` plans its trajectory from the belief world's
finger positions, but ICON tracks it from its own last setpoint. After a close
onto a part the two differ (the setpoint sits inside the width the fingers
stopped at), so the first step of the next open is faster than the planner
meant, and on the reBot's jaws it breaks their velocity limit: ICON refuses the
setpoint ("Queried setpoint violated the velocity joint limits"), runs its
safety action and leaves the module deactivated. This skill instead runs ICON's
`intrinsic.point_to_point_move`, which starts from that setpoint, checks the
sensed width, and then sets the belief world's finger joints to what ICON
senses, so the world matches the jaws again.
"""

import time
from collections.abc import Sequence

from intrinsic.icon.actions import point_to_point_move_pb2
from intrinsic.icon.equipment import resolved_dependency_utils
from intrinsic.icon.python import icon_api
from intrinsic.skills.proto import footprint_pb2
from intrinsic.skills.python import skill_interface
from intrinsic.world.proto import (
  object_world_refs_pb2,
  object_world_updates_pb2,
)

from skills.gripper import open_icon_jaws_pb2 as pb

INVALID_INPUT = 2301
NOT_REACHED = 2302

_ACTION = "intrinsic.point_to_point_move"
_DEFAULT_TOLERANCE_M = 0.003
_DEFAULT_TIMEOUT_S = 10.0
# The jaws' sensed position trails the move's end: wait before reading it.
_SETTLE_S = 0.5


def _optional(params, field, default):
  return getattr(params, field) if params.HasField(field) else default


def finger_goal(width_m: float, num_joints: int) -> list[float]:
  """Each finger joint's position for `width_m` between the fingers."""
  return [-width_m / num_joints] * num_joints


def sensed_width(positions: Sequence[float]) -> float:
  """The width between the fingers for their joint positions."""
  return -sum(positions)


def fit_to_object(sensed: Sequence[float], num_joints: int) -> list[float]:
  """The sensed values for a world object with `num_joints` joints: a one-joint
  part on a two-finger object is repeated; any other mismatch is an error."""
  values = [float(v) for v in sensed]
  if len(values) == num_joints:
    return values
  if len(values) == 1:
    return values * num_joints
  raise skill_interface.SkillError(
    INVALID_INPUT,
    f"ICON reports {len(values)} finger joints, the world object has "
    f"{num_joints}",
  )


def _check(params: pb.OpenIconJawsParams) -> None:
  missing = [
    name
    for name in ("gripper_part", "gripper_object")
    if not getattr(params, name)
  ]
  if not params.HasField("icon"):
    missing.insert(0, "icon")
  if missing:
    raise skill_interface.SkillError(
      INVALID_INPUT, f"Missing parameter(s): {', '.join(missing)}"
    )
  if params.width_m <= 0.0:
    raise skill_interface.SkillError(
      INVALID_INPUT, f"width_m must be positive, got {params.width_m}"
    )
  if _optional(params, "tolerance_m", _DEFAULT_TOLERANCE_M) <= 0.0:
    raise skill_interface.SkillError(
      INVALID_INPUT, "tolerance_m must be positive"
    )
  if _optional(params, "timeout_s", _DEFAULT_TIMEOUT_S) <= 0.0:
    raise skill_interface.SkillError(
      INVALID_INPUT, "timeout_s must be positive"
    )


def _joints_update(name: str, positions: Sequence[float]):
  """A belief-world write of the finger joints, for a preview."""
  return object_world_updates_pb2.ObjectWorldUpdate(
    update_object_joints=object_world_updates_pb2.UpdateObjectJointsRequest(
      object=object_world_refs_pb2.ObjectReference(
        by_name=object_world_refs_pb2.ObjectReferenceByName(object_name=name)
      ),
      joint_positions=list(positions),
    )
  )


class OpenIconJaws(skill_interface.Skill):
  """Opens ICON jaws to a width and syncs the belief fingers to the result."""

  def get_footprint(self, request, context) -> footprint_pb2.Footprint:
    return footprint_pb2.Footprint(
      object_reservation=[
        footprint_pb2.ObjectWorldReservation(
          type=footprint_pb2.ObjectWorldReservation.WRITE,
          object=object_world_refs_pb2.ObjectReferenceByName(
            object_name=request.params.gripper_object
          ),
        )
      ]
    )

  def preview(self, request, context) -> pb.OpenIconJawsResult:
    """The goal width, with the finger joints recorded at it, not set."""
    params = request.params
    _check(params)
    gripper = context.object_world.get_kinematic_object(params.gripper_object)
    goal = finger_goal(params.width_m, len(gripper.joint_positions))
    context.record_world_update(
      _joints_update(params.gripper_object, goal), elapsed=0.0, duration=0.0
    )
    return pb.OpenIconJawsResult(sensed_width_m=params.width_m)

  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.OpenIconJawsParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.OpenIconJawsResult:
    params = request.params
    _check(params)
    part = params.gripper_part
    world = context.object_world
    gripper = world.get_kinematic_object(params.gripper_object)

    client = resolved_dependency_utils.connect_to_icon_resolved_dependency(
      params.icon
    ).client
    config = next(
      (c for c in client.get_config().part_configs if c.name == part), None
    )
    if config is None:
      raise skill_interface.SkillError(
        INVALID_INPUT, f"The ICON module has no part '{part}'"
      )
    count = config.generic_config.joint_position_config.num_joints
    if count < 1:
      raise skill_interface.SkillError(
        INVALID_INPUT, f"ICON part '{part}' has no joints"
      )
    fixed = point_to_point_move_pb2.PointToPointMoveFixedParams(
      goal_position={"joints": finger_goal(params.width_m, count)},
      goal_velocity={"joints": [0.0] * count},
    )
    with client.start_session([part]) as session:
      action = session.add_action(icon_api.Action(1, _ACTION, part, fixed))
      done = session.start_action_and_wait(
        action,
        timeout_s=_optional(params, "timeout_s", _DEFAULT_TIMEOUT_S),
      )
      time.sleep(_SETTLE_S)

    sensed = [
      js.position_sensed
      for js in client.get_status().part_status[part].joint_states
    ]
    # The world follows the jaws whether or not they got there.
    world.update_joint_positions(
      gripper, fit_to_object(sensed, len(gripper.joint_positions))
    )
    width = sensed_width(sensed)
    tolerance = _optional(params, "tolerance_m", _DEFAULT_TOLERANCE_M)
    if not done or abs(width - params.width_m) > tolerance:
      raise skill_interface.SkillError(
        NOT_REACHED,
        f"The jaws are {width * 1000:.1f} mm apart, not "
        f"{params.width_m * 1000:.1f} mm"
        + ("" if done else " (the move did not finish in time)"),
      )
    return pb.OpenIconJawsResult(sensed_width_m=width)
