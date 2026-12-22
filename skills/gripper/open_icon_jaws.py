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
safety action and faults. This skill instead runs ICON's
`intrinsic.point_to_point_move`, which starts from that setpoint, checks the
sensed width, and then sets the belief world's finger joints to ICON's
setpoint, so the next move_gripper_joints starts where ICON is
(skills/gripper/icon_jaws.py). Not to the sensed width: the claw parks up to
about 0.8 mm short of its setpoint, and a close planned from there faulted ICON
the same way (research/REAL_ARM_DOOR_CLOSE.md, C6).
"""

import time

from intrinsic.icon.actions import point_to_point_move_pb2
from intrinsic.icon.equipment import resolved_dependency_utils
from intrinsic.icon.python import icon_api
from intrinsic.skills.python import skill_interface

from skills.gripper import icon_jaws
from skills.gripper import open_icon_jaws_pb2 as pb

INVALID_INPUT = 2301
NOT_REACHED = 2302

_ACTION = "intrinsic.point_to_point_move"
_DEFAULT_TOLERANCE_M = 0.003
_DEFAULT_TIMEOUT_S = 10.0
# The jaws' sensed position trails the move's end: wait before reading it.
_SETTLE_S = 0.5

finger_goal = icon_jaws.finger_goal
sensed_width = icon_jaws.width_of


def fit_to_object(values, num_joints: int) -> list[float]:
  """ICON's finger values for a world object with `num_joints` joints."""
  return icon_jaws.fit_to_object(values, num_joints, INVALID_INPUT)


def _optional(params, field, default):
  return getattr(params, field) if params.HasField(field) else default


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


class OpenIconJaws(skill_interface.Skill):
  """Opens ICON jaws to a width and records ICON's setpoint as the belief
  fingers."""

  def get_footprint(self, request, context):
    return icon_jaws.gripper_footprint(request.params.gripper_object)

  def preview(self, request, context) -> pb.OpenIconJawsResult:
    """The goal width, with the finger joints recorded at it, not set."""
    params = request.params
    _check(params)
    gripper = context.object_world.get_kinematic_object(params.gripper_object)
    goal = finger_goal(params.width_m, len(gripper.joint_positions))
    context.record_world_update(
      icon_jaws.joints_update(params.gripper_object, goal),
      elapsed=0.0,
      duration=0.0,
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
    count = icon_jaws.part_joint_count(client, part, INVALID_INPUT)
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

    setpoint, sensed = icon_jaws.read_fingers(client, part)
    # The world takes ICON's setpoint whether or not the jaws got there: the
    # next move_gripper_joints starts from it (icon_jaws.py).
    icon_jaws.record_setpoint(world, gripper, setpoint, INVALID_INPUT)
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
