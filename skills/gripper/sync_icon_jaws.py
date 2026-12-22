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

"""Skill: record ICON's setpoint for the jaws as the belief fingers.

`ai.intrinsic.move_gripper_joints` starts its trajectory from the belief
world's finger joints; ICON tracks from its own last setpoint. Any gap between
them is closed in one cycle, which breaks the jaws' velocity limit and faults
ICON (skills/gripper/icon_jaws.py). The IconJaws adapter runs this skill before
every move_gripper_joints, so a close starts where ICON is, whatever moved the
jaws last: a deploy, a hand, a recovery, or an open that parked short.
"""

from intrinsic.icon.equipment import resolved_dependency_utils
from intrinsic.skills.python import skill_interface

from skills.gripper import icon_jaws
from skills.gripper import sync_icon_jaws_pb2 as pb

INVALID_INPUT = 2311


def _check(params: pb.SyncIconJawsParams) -> None:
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


class SyncIconJaws(skill_interface.Skill):
  """Sets the belief fingers to ICON's setpoint; moves nothing."""

  def get_footprint(self, request, context):
    return icon_jaws.gripper_footprint(request.params.gripper_object)

  def preview(self, request, context) -> pb.SyncIconJawsResult:
    """ICON is not read in a preview: the belief fingers stay as they are."""
    params = request.params
    _check(params)
    gripper = context.object_world.get_kinematic_object(params.gripper_object)
    width = icon_jaws.width_of(gripper.joint_positions)
    return pb.SyncIconJawsResult(
      setpoint_width_m=width, sensed_width_m=width, previous_width_m=width
    )

  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.SyncIconJawsParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.SyncIconJawsResult:
    params = request.params
    _check(params)
    world = context.object_world
    gripper = world.get_kinematic_object(params.gripper_object)
    previous = icon_jaws.width_of(gripper.joint_positions)
    client = resolved_dependency_utils.connect_to_icon_resolved_dependency(
      params.icon
    ).client
    icon_jaws.part_joint_count(client, params.gripper_part, INVALID_INPUT)
    setpoint, sensed = icon_jaws.read_fingers(client, params.gripper_part)
    icon_jaws.record_setpoint(world, gripper, setpoint, INVALID_INPUT)
    return pb.SyncIconJawsResult(
      setpoint_width_m=icon_jaws.width_of(setpoint),
      sensed_width_m=icon_jaws.width_of(sensed),
      previous_width_m=previous,
    )
