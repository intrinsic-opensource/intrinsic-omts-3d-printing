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

"""What the ICON jaw skills share: the fingers' geometry, ICON's part and
its setpoint (skills/gripper/move_icon_jaws.py says why every jaw move starts
from ICON's setpoint).
"""

from collections.abc import Sequence
from typing import Any

from intrinsic.skills.proto import footprint_pb2
from intrinsic.skills.python import skill_interface
from intrinsic.world.proto import (
  object_world_refs_pb2,
  object_world_updates_pb2,
)


def finger_goal(width_m: float, num_joints: int) -> list[float]:
  """Each finger joint's position for `width_m` between the fingers."""
  return [-width_m / num_joints] * num_joints


def width_of(positions: Sequence[float]) -> float:
  """The width between the fingers for their joint positions."""
  return -sum(positions)


def part_joint_count(client: Any, part: str, invalid_code: int) -> int:
  """The number of joints of ICON's `part`; an error if there is no such
  part or it has none."""
  config = next(
    (c for c in client.get_config().part_configs if c.name == part), None
  )
  if config is None:
    raise skill_interface.SkillError(
      invalid_code, f"The ICON module has no part '{part}'"
    )
  count = config.generic_config.joint_position_config.num_joints
  if count < 1:
    raise skill_interface.SkillError(
      invalid_code, f"ICON part '{part}' has no joints"
    )
  return count


def read_fingers(client: Any, part: str) -> tuple[list[float], list[float]]:
  """ICON's (setpoint, sensed) finger joint positions of `part`."""
  states = client.get_status().part_status[part].joint_states
  setpoint = [js.position_commanded_last_cycle for js in states]
  sensed = [js.position_sensed for js in states]
  return setpoint, sensed


def joints_update(name: str, positions: Sequence[float]):
  """A belief-world write of the finger joints, for a preview."""
  return object_world_updates_pb2.ObjectWorldUpdate(
    update_object_joints=object_world_updates_pb2.UpdateObjectJointsRequest(
      object=object_world_refs_pb2.ObjectReference(
        by_name=object_world_refs_pb2.ObjectReferenceByName(object_name=name)
      ),
      joint_positions=list(positions),
    )
  )


def gripper_footprint(object_name: str):
  """A footprint writing the gripper's world object."""
  return footprint_pb2.Footprint(
    object_reservation=[
      footprint_pb2.ObjectWorldReservation(
        type=footprint_pb2.ObjectWorldReservation.WRITE,
        object=object_world_refs_pb2.ObjectReferenceByName(
          object_name=object_name
        ),
      )
    ]
  )
