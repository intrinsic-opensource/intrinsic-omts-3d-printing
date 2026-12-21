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

"""Skill: wait for ICON jaws to stop, and check they hold the part.

Step 3 of research/REAL_ARM_CLUSTER_PICK.md. After the close onto a part
(`ai.intrinsic.move_gripper_joints`, which reports done before the real jaws
stop), this reads the sensed width until it stops changing, sets the belief
world's finger joints to it, and fails unless it is the part's: in step 7e the
jaws stopped on the 40 mm cube at 38.8 to 40.2 mm, and closed to 36 mm on
nothing. It replaces 7e's 5 s waits and finger reads by hand. It commands
nothing, so it is safe after any close.
"""

import math
import time

from intrinsic.icon.equipment import resolved_dependency_utils
from intrinsic.skills.proto import footprint_pb2
from intrinsic.skills.python import skill_interface
from intrinsic.world.proto import object_world_refs_pb2

from skills.gripper import check_icon_jaws_pb2 as pb
from skills.gripper import jaw_wait
from skills.gripper.open_icon_jaws import fit_to_object, sensed_width

INVALID_INPUT = 2311
NOT_HELD = 2312

_DEFAULT_TIMEOUT_S = 15.0


def _check(params: pb.CheckIconJawsParams) -> None:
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
  low, high = params.min_width_m, params.max_width_m
  if not (math.isfinite(low) and math.isfinite(high) and 0.0 < low <= high):
    raise skill_interface.SkillError(
      INVALID_INPUT,
      f"Need 0 < min_width_m <= max_width_m, got {low} and {high}",
    )
  timeout = (
    params.timeout_s if params.HasField("timeout_s") else _DEFAULT_TIMEOUT_S
  )
  if not (math.isfinite(timeout) and timeout > 0.0):
    raise skill_interface.SkillError(
      INVALID_INPUT, "timeout_s must be positive"
    )


def verdict(width_m: float, low_m: float, high_m: float) -> str | None:
  """Why jaws stopped at `width_m` do not hold a part that stops them between
  `low_m` and `high_m`; None if they hold it."""
  if width_m < low_m:
    return (
      f"closed to {width_m * 1000:.1f} mm, under the part's "
      f"{low_m * 1000:.1f} mm: nothing between the jaws"
    )
  if width_m > high_m:
    return (
      f"stopped at {width_m * 1000:.1f} mm, over the part's "
      f"{high_m * 1000:.1f} mm: something else between the jaws, or they "
      "jammed"
    )
  return None


class CheckIconJaws(skill_interface.Skill):
  """Waits for ICON jaws to stop and checks the width they stopped at."""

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

  def preview(self, request, context) -> pb.CheckIconJawsResult:
    """A hold at the middle of the range; nothing recorded, as the close
    before it has already put the fingers at its goal."""
    params = request.params
    _check(params)
    return pb.CheckIconJawsResult(
      sensed_width_m=(params.min_width_m + params.max_width_m) / 2.0
    )

  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.CheckIconJawsParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.CheckIconJawsResult:
    params = request.params
    _check(params)
    part = params.gripper_part
    world = context.object_world
    gripper = world.get_kinematic_object(params.gripper_object)
    client = resolved_dependency_utils.connect_to_icon_resolved_dependency(
      params.icon
    ).client
    status = client.get_status().part_status
    if part not in status:
      raise skill_interface.SkillError(
        INVALID_INPUT, f"The ICON module has no part '{part}'"
      )

    def read_sensed() -> list[float]:
      return [
        js.position_sensed
        for js in client.get_status().part_status[part].joint_states
      ]

    timeout = (
      params.timeout_s if params.HasField("timeout_s") else _DEFAULT_TIMEOUT_S
    )
    _, ended = jaw_wait.wait_for_jaws(
      lambda: sensed_width(read_sensed()),
      jaw_wait.Wait(timeout_s=timeout),
      sleep=time.sleep,
    )
    sensed = read_sensed()
    # The world follows the jaws, held or not.
    world.update_joint_positions(
      gripper,
      fit_to_object(sensed, len(gripper.joint_positions), INVALID_INPUT),
    )
    width = sensed_width(sensed)
    if ended is jaw_wait.Ended.TIMED_OUT:
      raise skill_interface.SkillError(
        NOT_HELD,
        f"The jaws were still moving after {timeout:g} s, at "
        f"{width * 1000:.1f} mm",
      )
    why = verdict(width, params.min_width_m, params.max_width_m)
    if why is not None:
      raise skill_interface.SkillError(NOT_HELD, f"The jaws {why}")
    return pb.CheckIconJawsResult(sensed_width_m=width)
