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

"""Puts the printed part into the world, from its installed asset (step 5g).

Clears the bed (the previous print and the stock part, if they exist), then
creates the target the job's file names (`src/core/printed_targets.py`) from its
installed scene-object asset with intrinsic-core's `create_object` skill, as one
world object whatever the part, on the printer's bed frame. The cycle then names
that one object. `create_object` changes the belief world only; the simulation
follows only after a reset (`src/printed_part.py`).
"""

from collections.abc import Mapping

from intrinsic.assets.proto import id_pb2
from intrinsic.math.proto import point_pb2, pose_pb2, quaternion_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments
from intrinsic.world.proto import (
  object_world_refs_pb2,
  object_world_updates_pb2,
)

from src.core import printed_targets
from src.core.config import PrinterConfig
from src.utils.math_utils import create_transform_node_ref

ASSET_PACKAGE = "ai.intrinsic"


def _pose(pose: printed_targets.Pose) -> pose_pb2.Pose:
  (x, y, z), (qx, qy, qz, qw) = pose
  return pose_pb2.Pose(
    position=point_pb2.Point(x=x, y=y, z=z),
    orientation=quaternion_pb2.Quaternion(x=qx, y=qy, z=qz, w=qw),
  )


def _remove_if_present(
  solution: deployments.Solution, object_name: str
) -> bt.Node:
  """Deletes a world object; succeeds when it is not there."""
  delete = solution.skills.ai.intrinsic.update_world(
    update=object_world_updates_pb2.ObjectWorldUpdate(
      delete_object=object_world_updates_pb2.DeleteObjectRequest(
        object=object_world_refs_pb2.ObjectReference(
          by_name=object_world_refs_pb2.ObjectReferenceByName(
            object_name=object_name
          )
        )
      )
    )
  )
  return bt.Fallback(
    name=f"Remove {object_name} if present",
    children=[
      bt.Task(action=delete, name=f"Remove {object_name}"),
      bt.Sequence(name=f"{object_name} is not there", children=[]),
    ],
  )


def build_create_printed_part_subtree(
  solution: deployments.Solution,
  targets: Mapping[str, dict],
  file_name: str,
  printer: PrinterConfig,
  name: str = "Create the printed part",
) -> bt.Node:
  """Clear the bed, then create the part `file_name` (a CEL expression) names.

  Args:
      solution: Connected deployment, with `update_world` and `create_object`.
      targets: The target library (`configs/rebot/targets.yaml`'s `targets`).
      file_name: CEL expression for the printed file's name.
      printer: Printer config: the object name, the bed frame, what to clear.
  """
  create = solution.skills.ai.intrinsic.create_object
  branches = []
  for target_name, entry in targets.items():
    pattern = printed_targets.file_pattern(
      printed_targets.match_stem(target_name, entry)
    )
    target = printed_targets.PrintedTarget(
      name=target_name,
      pose_estimator_id=entry["pose_estimator_id"],
      confidence_threshold=float(entry["confidence_threshold"]),
      size_m=tuple(float(v) for v in entry["size_m"]),
      lying=bool(entry.get("lying", False)),
    )
    action = create(
      object_to_create=id_pb2.Id(package=ASSET_PACKAGE, name=target_name),
      object_names=[printer.workpiece_name],
      create_at_frame=create_transform_node_ref(
        printer.printer_object_name, printer.bed_frame
      ),
      attach_to_create_at_frame=False,
      poses=[_pose(printed_targets.rest_pose(target))],
    )
    branches.append(
      bt.Selector.Branch(
        condition=bt.Blackboard(
          f"{file_name}.matches({printed_targets.cel_string(pattern)})"
        ),
        node=bt.Task(action=action, name=f"Create {target_name} on the bed"),
      )
    )
  branches.append(
    bt.Selector.Branch(
      condition=None,
      node=bt.Fail(
        failure_message="No target matches the printed file",
        name="No target for the printed file",
      ),
    )
  )
  return bt.Sequence(
    name=name,
    children=[
      *(_remove_if_present(solution, n) for n in printer.clear_objects),
      bt.Selector(branches=branches, name="Create the target"),
    ],
  )
