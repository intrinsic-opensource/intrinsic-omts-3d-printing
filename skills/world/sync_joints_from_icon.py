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

"""Skill: set the belief world's joints to what ICON senses.

Step 4 of research/REAL_ARM_CLUSTER_PICK.md, the known start. On a real
deployment the belief world's joints change only when a skill runs. After an
E-stop, a fault recovery or the arm moved by hand, they no longer match the
arm, and the planner checks collisions from the wrong pose. In step 7e that was
fixed by hand with tools/world:sync_joints_from_icon --write; this is the same
code, run as the tree's first node. It commands nothing.
"""

from collections.abc import Sequence

from intrinsic.icon.equipment import resolved_dependency_utils
from intrinsic.skills.proto import footprint_pb2
from intrinsic.skills.python import skill_interface
from intrinsic.world.proto import object_world_refs_pb2

from skills.world import sync_joints_from_icon_pb2 as pb

INVALID_INPUT = 2401
MISMATCH = 2402


def _check(params: pb.SyncJointsFromIconParams) -> None:
  if not params.HasField("icon"):
    raise skill_interface.SkillError(INVALID_INPUT, "Missing parameter: icon")
  if not params.parts:
    raise skill_interface.SkillError(
      INVALID_INPUT, "Name at least one part to sync"
    )
  objects = []
  for i, p in enumerate(params.parts):
    if not p.icon_part or not p.world_object:
      raise skill_interface.SkillError(
        INVALID_INPUT, f"parts[{i}] needs icon_part and world_object"
      )
    objects.append(p.world_object)
  if len(set(objects)) != len(objects):
    raise skill_interface.SkillError(
      INVALID_INPUT, f"A world object is named twice: {objects}"
    )


def fit_to_object(
  sensed: Sequence[float], num_joints: int, part: str, obj: str
) -> list[float]:
  """The sensed values for a world object with `num_joints` joints: a one-joint
  part on a two-finger object (both fingers at the same value) is repeated;
  any other mismatch is an error."""
  values = [float(v) for v in sensed]
  if len(values) == num_joints:
    return values
  if len(values) == 1:
    return values * num_joints
  raise skill_interface.SkillError(
    MISMATCH,
    f"ICON part '{part}' reports {len(values)} joints, world object '{obj}' "
    f"has {num_joints}",
  )


class SyncJointsFromIcon(skill_interface.Skill):
  """Writes each ICON part's sensed joint positions to its world object."""

  def get_footprint(self, request, context) -> footprint_pb2.Footprint:
    return footprint_pb2.Footprint(
      object_reservation=[
        footprint_pb2.ObjectWorldReservation(
          type=footprint_pb2.ObjectWorldReservation.WRITE,
          object=object_world_refs_pb2.ObjectReferenceByName(
            object_name=p.world_object
          ),
        )
        for p in request.params.parts
      ]
    )

  def preview(self, request, context) -> pb.SyncJointsFromIconResult:
    """Nothing to sync: in a preview the belief world is the plan's."""
    _check(request.params)
    return pb.SyncJointsFromIconResult()

  def execute(
    self,
    request: skill_interface.ExecuteRequest[pb.SyncJointsFromIconParams],
    context: skill_interface.ExecuteContext,
  ) -> pb.SyncJointsFromIconResult:
    params = request.params
    _check(params)
    client = resolved_dependency_utils.connect_to_icon_resolved_dependency(
      params.icon
    ).client
    status = client.get_status().part_status
    world = context.object_world
    # Everything is read and checked before anything is written, so a bad
    # part leaves the world as it was.
    writes = []
    for p in params.parts:
      if p.icon_part not in status:
        raise skill_interface.SkillError(
          MISMATCH,
          f"The ICON module has no part '{p.icon_part}': {sorted(status)}",
        )
      obj = world.get_kinematic_object(p.world_object)
      belief = [float(v) for v in obj.joint_positions]
      sensed = fit_to_object(
        [js.position_sensed for js in status[p.icon_part].joint_states],
        len(belief),
        p.icon_part,
        p.world_object,
      )
      change = max(
        (abs(a - b) for a, b in zip(belief, sensed, strict=True)),
        default=0.0,
      )
      writes.append((p, obj, sensed, change))
    result = pb.SyncJointsFromIconResult()
    for p, obj, sensed, change in writes:
      world.update_joint_positions(obj, sensed)
      result.parts.add(
        icon_part=p.icon_part, world_object=p.world_object, max_change=change
      )
    return result
