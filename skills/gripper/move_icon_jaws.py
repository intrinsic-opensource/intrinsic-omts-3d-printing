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

"""Skill: move jaws that are a part of an ICON module, from ICON's setpoint.

ICON tracks a part from its own last setpoint and refuses a trajectory that
starts elsewhere: it closes the gap at the jaws' full system speed, overshoots
their velocity limit ("Queried setpoint violated the velocity joint limits"),
its safety action fails on the same check, and ICON faults.
`ai.intrinsic.move_gripper_joints` starts its trajectory from the belief
world's finger joints, which ICON keeps at the sensed width, and the reBot's
claw almost never sits at its setpoint: holding a part the setpoint is 5-6 mm
inside it (the 40 mm cube, 2026-12-22), and after a move the soft position loop
parks the claw up to about 0.6 mm off it against the linkage's friction. Both
faulted ICON (research/REAL_ARM.md#6-faults-and-recovery).

So every jaw move goes through this skill instead: ICON's
`intrinsic.point_to_point_move`, which starts from that setpoint, then a check
of the sensed width (skipped with `may_stop_short`, for a close onto a part,
whose fingers stop on it and press with the module's grip). It writes nothing
to the belief world: ICON keeps the finger joints in step (a write is
overwritten within 0.2 s).
"""

import time

from intrinsic.icon.actions import point_to_point_move_pb2
from intrinsic.icon.equipment import resolved_dependency_utils
from intrinsic.icon.python import icon_api
from intrinsic.skills.python import skill_interface

from skills.gripper import icon_jaws
from skills.gripper import move_icon_jaws_pb2 as pb

INVALID_INPUT = 2301
NOT_REACHED = 2302

_ACTION = "intrinsic.point_to_point_move"
_DEFAULT_TOLERANCE_M = 0.003
_DEFAULT_TIMEOUT_S = 10.0
# The jaws' sensed position trails the move's end: wait before reading it.
_SETTLE_S = 0.5

finger_goal = icon_jaws.finger_goal
sensed_width = icon_jaws.width_of


def _optional(params, field, default):
  return getattr(params, field) if params.HasField(field) else default


def _check(params: pb.MoveIconJawsParams) -> None:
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
  if params.width_m < 0.0:
    raise skill_interface.SkillError(
      INVALID_INPUT, f"width_m must not be negative, got {params.width_m}"
    )
  if _optional(params, "tolerance_m", _DEFAULT_TOLERANCE_M) <= 0.0:
    raise skill_interface.SkillError(
      INVALID_INPUT, "tolerance_m must be positive"
    )
  if _optional(params, "timeout_s", _DEFAULT_TIMEOUT_S) <= 0.0:
    raise skill_interface.SkillError(
      INVALID_INPUT, "timeout_s must be positive"
    )


class MoveIconJaws(skill_interface.Skill):
  """Moves ICON jaws to a width from ICON's setpoint and checks the result."""

  def get_footprint(self, request, context):
    return icon_jaws.gripper_footprint(request.params.gripper_object)

  def preview(self, request, context) -> pb.MoveIconJawsResult:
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
    return pb.MoveIconJawsResult(
      sensed_width_m=params.width_m, setpoint_width_m=params.width_m
    )

  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.MoveIconJawsParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.MoveIconJawsResult:
    del context  # ICON keeps the belief fingers in step
    params = request.params
    _check(params)
    part = params.gripper_part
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
    width = sensed_width(sensed)
    if not done:
      raise skill_interface.SkillError(
        NOT_REACHED,
        f"The jaws' move did not finish in time (at {width * 1000:.1f} mm, "
        f"for {params.width_m * 1000:.1f} mm)",
      )
    tolerance = _optional(params, "tolerance_m", _DEFAULT_TOLERANCE_M)
    if not params.may_stop_short and abs(width - params.width_m) > tolerance:
      raise skill_interface.SkillError(
        NOT_REACHED,
        f"The jaws are {width * 1000:.1f} mm apart, not "
        f"{params.width_m * 1000:.1f} mm",
      )
    return pb.MoveIconJawsResult(
      sensed_width_m=width, setpoint_width_m=sensed_width(setpoint)
    )
