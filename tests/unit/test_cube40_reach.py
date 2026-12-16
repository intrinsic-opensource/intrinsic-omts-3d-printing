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

"""The cube cell's numbers in configs/rebot/cube40.updates.pbtxt.

Its header derives them from a RealSense measurement and states the arm's joint
margins; this reproduces them offline with research/tools (IK of the reBot),
so an edit of the camera, the cube or `view` that breaks the derivation or the
reach fails here.
"""

import math
import pathlib

import numpy as np
from absl.testing import absltest
from google.protobuf import text_format
from intrinsic.world.proto import object_world_updates_pb2

from research.tools import cell, kin

_UPDATES = pathlib.Path("configs/rebot/cube40.updates.pbtxt")
_CUBE = "test_cuboid_40x40x40"
# The measured cube, from the point under the camera (header of the updates).
_CUBE_FROM_CAMERA = np.array([0.474, -0.134])
_CUBE_YAW_DEG = 47.6
_TILT_DEG = 75.0
_APPROACH_OFFSET_M = 0.06
_MIN_MARGIN_RAD = 0.3
# With the real arm's application limits (research/tools/kin.py, joint2 at most
# 2.97 rad), the grasp reaches joint2 2.78 rad: 0.19 rad from its limit.
_MIN_GRASP_MARGIN_RAD = 0.15


def _transforms() -> dict[str, np.ndarray]:
  """Pose a_t_b by the name of the object or frame each update moves."""
  updates = object_world_updates_pb2.ObjectWorldUpdates()
  text_format.Parse(_UPDATES.read_text(encoding="utf-8"), updates)
  poses = {}
  for update in updates.updates:
    if not update.HasField("update_transform"):
      continue
    node = update.update_transform.node_to_update.by_name
    name = node.frame.frame_name or node.object.object_name
    t = update.update_transform.a_t_b
    p, q = t.position, t.orientation
    poses[name] = cell.pose((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
  return poses


def _margin(goal: np.ndarray) -> float:
  rng = np.random.default_rng(0)
  return max(
    (kin.limit_margin(q) for q in kin.ik(goal, 40, rng)), default=-math.inf
  )


class Cube40ReachTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    cell.set_parameters()
    self.poses = _transforms()
    self.view = self.poses["view"]
    self.camera = self.view @ cell.tool_t_camera()
    self.cube = self.poses[_CUBE]

  def test_the_camera_has_the_measured_angles_and_a_rounded_position(self):
    camera = self.camera
    forward, right, down = camera[:3, 2], camera[:3, 0], camera[:3, 1]
    np.testing.assert_allclose(camera[:3, 3], [0.196, 0.029, 0.324], atol=0.001)
    # calibrate_scene's pitch, roll (of camera_link) and yaw to the wall.
    self.assertAlmostEqual(
      math.degrees(-math.asin(forward[2])), 29.6, delta=0.1
    )
    self.assertAlmostEqual(
      math.degrees(math.atan2(-right[2], -down[2])), -1.3, delta=0.1
    )
    self.assertAlmostEqual(
      math.degrees(math.atan2(forward[1], forward[0])), -4.24, delta=0.05
    )

  def test_the_cube_is_the_measured_offset_from_the_camera(self):
    np.testing.assert_allclose(
      self.cube[:2, 3], self.camera[:2, 3] + _CUBE_FROM_CAMERA, atol=0.001
    )
    self.assertAlmostEqual(self.cube[2, 3], 0.020, places=4)
    yaw = math.degrees(math.atan2(self.cube[1, 0], self.cube[0, 0]))
    self.assertAlmostEqual(yaw, _CUBE_YAW_DEG, delta=0.05)

  def test_view_grasp_and_pregrasp_are_reachable_with_margin(self):
    x, y, z = self.cube[:3, 3]
    # The yaw the arm reaches: the measured one less a quarter turn.
    grasp = cell.grasp_pose(x, y, z, _TILT_DEG, _CUBE_YAW_DEG - 90.0)
    pre = grasp.copy()
    pre[:3, 3] -= _APPROACH_OFFSET_M * grasp[:3, 2]
    for name, goal in (("view", self.view), ("grasp", grasp), ("pre", pre)):
      minimum = _MIN_GRASP_MARGIN_RAD if name == "grasp" else _MIN_MARGIN_RAD
      self.assertGreaterEqual(_margin(goal), minimum, name)


if __name__ == "__main__":
  absltest.main()
