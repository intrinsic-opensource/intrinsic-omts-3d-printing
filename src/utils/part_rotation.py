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

"""Helpers for taking several parts in turn (`AppConfig.parts`).

The bed holds one part at a time, so between parts the previous one is moved
to its parking spot and the next to the bed in the belief world; the next
`executive.run` then starts from the belief world (`start_from_world_state`)
so the simulation follows.
"""

import dataclasses
import math
from collections.abc import Sequence

from intrinsic.math.python import data_types

from src.core.config import AppConfig, PartConfig


def part_configs(config: AppConfig) -> list[AppConfig]:
  """One AppConfig per part, for a single cycle of that part.

  Each copy has the part's pose estimator, scene object and workpiece, and one
  cycle (the rotation repeats the list, not the cycle).

  Args:
      config: The cell configuration, with `parts`.

  Returns:
      The configurations in the order of `config.parts`.

  Raises:
      ValueError: If `config.parts` is empty.
  """
  if not config.parts:
    raise ValueError("The configuration has no 'parts' to rotate through.")
  return [
    dataclasses.replace(
      config,
      vision=dataclasses.replace(
        config.vision,
        pose_estimator_id=part.pose_estimator_id,
        scene_object_id=part.scene_object_id,
      ),
      cycle=dataclasses.replace(
        config.cycle, workpiece_id=part.workpiece_id, num_cycles=1
      ),
    )
    for part in config.parts
  ]


def _pose(values: Sequence[float]) -> data_types.Pose3:
  x, y, z, yaw_degrees = values
  return data_types.Pose3(
    data_types.Rotation3.from_euler_angles(
      rpy_radians=[0.0, 0.0, math.radians(yaw_degrees)]
    ),
    [x, y, z],
  )


def place_parts(
  world, parent_object: str, parts: Sequence[PartConfig], current: int
) -> None:
  """Puts `parts[current]` on the bed and parks every other part.

  Sets every part's pose, so it does not matter where they were before.

  Args:
      world: The belief `ObjectWorld` (`solution.world`).
      parent_object: Name of the object the poses are relative to.
      parts: The rotation's parts.
      current: Index of the part to put on the bed.

  Raises:
      KeyError: If a part's world object does not exist (import it first).
  """
  parent = world.get_object(parent_object) if parent_object != "root" else None
  node_a = parent if parent is not None else world.root
  for index, part in enumerate(parts):
    try:
      obj = world.get_object(part.workpiece_id)
    except Exception as e:
      raise KeyError(
        f"Part '{part.workpiece_id}' is not in the world: import it first."
      ) from e
    pose = _pose(part.bed_pose if index == current else part.parked_pose)
    world.update_transform(node_a=node_a, node_b=obj, a_t_b=pose)
