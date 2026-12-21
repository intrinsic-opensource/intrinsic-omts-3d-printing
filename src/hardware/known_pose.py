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

"""Known-pose localization: the part's pose comes from the belief world.

For a cell without a camera (the real reBot before its camera is mounted), in
`vision.infeed_mode: known_pose`. The part's pose is read from the belief world
when the tree is built, and the `ai.omts.plan_cuboid_grasp` skill turns it into
the grasp and pre-grasp frames, as it does with a camera estimate. The skill
takes the pose in its camera object's frame; naming the parent object (`root`)
as that object makes the pose the part's pose in the parent.
"""

from typing import Any

from intrinsic.math.python import proto_conversion as math_proto_conversion
from intrinsic.solutions import behavior_tree as bt

from src.core.config import VisionConfig
from src.hardware.vision import VisionInterface, target_limit_kwargs


def _world_object(world: Any, object_id: str) -> Any:
  """A world object by id or name, as the skill resolves it."""
  for name in (object_id, object_id.split(".")[-1]):
    try:
      return world.get_object(name)
    except Exception:  # pylint: disable=broad-exception-caught
      continue
  raise ValueError(f"No world object '{object_id}' for the known-pose part.")


class KnownPoseVision(VisionInterface):
  """Localizes the part at its belief-world pose; no camera.

  The pose is read once, when the tree is built. With no `cycle.return_shift`
  the return subtree puts the part back on the grasp frame, so later cycles
  find it where it was.
  """

  def __init__(self, solution: Any, config: VisionConfig) -> None:
    self._solution = solution
    self._scene_object_id = config.scene_object_id
    self._min_safe_z = config.min_safe_z
    self._target_limits = config.target_limits

  def build_capture_image_task(self, name: str | None = None) -> bt.Node:
    raise ValueError("The known-pose infeed has no camera to capture from.")

  def build_perception_and_spawn_task(
    self,
    approach_offset_z: float,
    parent_object: str,
    pregrasp_frame_name: str,
    grasp_frame_name: str,
    tool_object_name: str,
    tool_frame_name: str,
    publish_grasp_frames: bool = True,
    approach_tilt_degrees: float = 0.0,
    yaw_symmetry_degrees: float = 180.0,
    max_tries: int = 3,
    retry_delay_sec: float = 1.0,
    name: str | None = None,
  ) -> bt.Node:
    """Builds the grasp-frame task from the part's belief-world pose.

    `max_tries` and `retry_delay_sec` are unused: nothing here is uncertain.
    """
    del max_tries, retry_delay_sec
    world = self._solution.world
    parent = (
      world.root if parent_object == "root" else world.get_object(parent_object)
    )
    part = _world_object(world, self._scene_object_id)
    parent_t_part = world.get_transform(parent, part)
    action = self._solution.skills.ai.omts.plan_cuboid_grasp(
      camera_t_target=math_proto_conversion.pose_to_proto(parent_t_part),
      camera_name=parent_object,
      parent_object=parent_object,
      pregrasp_frame_name=pregrasp_frame_name,
      grasp_frame_name=grasp_frame_name,
      tool_object_name=tool_object_name,
      tool_frame_name=tool_frame_name,
      target_scene_object_id=self._scene_object_id,
      approach_offset_z=approach_offset_z,
      min_safe_z=self._min_safe_z,
      publish_grasp_frames=publish_grasp_frames,
      approach_tilt_degrees=approach_tilt_degrees,
      yaw_symmetry_degrees=yaw_symmetry_degrees,
      **target_limit_kwargs(self._target_limits),
    )
    return bt.Task(
      action=action,
      name=name or "Known-Pose Grasp Frame Update",
    )
