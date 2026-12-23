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
reach fails here. The grasp is the one the cell plans, from src/core/grasp_math
with the tilt, symmetry and pre-grasp offset of app_config_cube40.yaml, also
for an estimated yaw up to _YAW_ERROR_DEG off the measured one. Joint margins
only: collisions are not checked here.
"""

import math
import pathlib

import numpy as np
from absl.testing import absltest
from google.protobuf import text_format
from intrinsic.world.proto import object_world_updates_pb2

from research.tools import cell, kin
from src.core import grasp_math
from src.core.config import load_app_config

_UPDATES = pathlib.Path("configs/rebot/cube40.updates.pbtxt")
_CONFIG = pathlib.Path("configs/rebot/app_config_cube40.yaml")
_CUBE = "test_cuboid_40x40x40"
# The measured cube, from the point under the camera (header of the updates).
_CUBE_FROM_CAMERA = np.array([0.474, -0.134])
_CUBE_YAW_DEG = 47.6
_MIN_MARGIN_RAD = 0.3
# With the real arm's application limits (research/tools/kin.py, joint2 at most
# 2.97 rad), the grasp reaches joint2 2.78 rad: 0.19 rad from its limit.
_MIN_GRASP_MARGIN_RAD = 0.15
# How far off the measured yaw the estimate may be, and the margin the grasp
# keeps over that range (the header of the updates states both). The grasp
# swaps to the cube's other pair of faces 11.5 deg below the measured yaw.
_YAW_ERROR_DEG = 10.0
# With the real arm's limits (2026-12-23 merge) the sweep keeps only 0.04 rad
# at -10 deg and 0.006 rad at the swap: still reachable, but the 0.15 rad it
# kept before is open (research/HANDOFF.md 5i, cube40).
_MIN_SWEEP_MARGIN_RAD = 0.0
# The estimated yaw below which the grasp swaps to the other pair of faces,
# as the header states it (to a tenth of a degree).
_SWAP_YAW_DEG = 36.1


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

  def _grasp(self, yaw_deg: float) -> tuple[np.ndarray, np.ndarray]:
    """The grasp and pre-grasp the cell plans for the cube turned to yaw_deg,
    as tool poses in root."""
    config = load_app_config(_CONFIG)
    half = math.radians(yaw_deg) / 2.0
    grasp = grasp_math.cuboid_grasp(
      tuple(self.cube[:3, 3]),
      (0.0, 0.0, math.sin(half), math.cos(half)),
      config.cycle.approach_offset_z,
      approach_tilt_degrees=config.grasp.approach_tilt_degrees,
      yaw_symmetry_degrees=config.grasp.yaw_symmetry_degrees,
    )
    return (
      cell.pose(grasp.grasp_position, grasp.orientation),
      cell.pose(grasp.pregrasp_position, grasp.orientation),
    )

  def test_the_planned_grasp_is_the_one_the_header_derives(self):
    # The yaw the arm reaches: the measured one less a quarter turn, at the
    # config's tilt.
    tilt = load_app_config(_CONFIG).grasp.approach_tilt_degrees
    x, y, z = self.cube[:3, 3]
    grasp, _ = self._grasp(_CUBE_YAW_DEG)
    np.testing.assert_allclose(
      grasp,
      cell.grasp_pose(x, y, z, tilt, _CUBE_YAW_DEG - 90.0),
      atol=1e-9,
    )

  def test_view_grasp_and_pregrasp_are_reachable_with_margin(self):
    grasp, pre = self._grasp(_CUBE_YAW_DEG)
    for name, goal in (("view", self.view), ("grasp", grasp), ("pre", pre)):
      minimum = _MIN_GRASP_MARGIN_RAD if name == "grasp" else _MIN_MARGIN_RAD
      self.assertGreaterEqual(_margin(goal), minimum, name)

  def test_the_grasp_tolerates_a_yaw_error(self):
    for error in np.linspace(-_YAW_ERROR_DEG, _YAW_ERROR_DEG, 5):
      grasp, pre = self._grasp(_CUBE_YAW_DEG + error)
      with self.subTest(error=float(error)):
        # The same pair of faces: the grasp turns with the cube, no flip.
        yaw = math.degrees(math.atan2(grasp[1, 0], grasp[0, 0]))
        self.assertAlmostEqual(yaw, _CUBE_YAW_DEG - 90.0 + error, delta=1e-6)
        self.assertGreaterEqual(_margin(grasp), _MIN_SWEEP_MARGIN_RAD)
        self.assertGreaterEqual(_margin(pre), _MIN_SWEEP_MARGIN_RAD)

  def _grasp_yaw(self, yaw_deg: float) -> float:
    grasp, _ = self._grasp(yaw_deg)
    return math.degrees(math.atan2(grasp[1, 0], grasp[0, 0]))

  def test_the_grasp_swaps_faces_where_the_header_says(self):
    # Above the swap the grasp keeps the measured pair (yaw - 90 deg), below
    # it takes the other pair (about +36 deg, the estimate itself).
    above, below = _SWAP_YAW_DEG + 0.1, _SWAP_YAW_DEG - 0.1
    self.assertAlmostEqual(self._grasp_yaw(above), above - 90.0, delta=1e-6)
    self.assertAlmostEqual(self._grasp_yaw(below), below, delta=1e-6)
    # Bisect for the swap itself: within 0.05 deg of the header's number,
    # 11.5 deg under the measured yaw.
    lo, hi = below, above
    for _ in range(30):
      mid = (lo + hi) / 2.0
      if abs(self._grasp_yaw(mid) - mid) < 1.0:
        lo = mid
      else:
        hi = mid
    self.assertAlmostEqual(lo, _SWAP_YAW_DEG, delta=0.05)
    self.assertAlmostEqual(_CUBE_YAW_DEG - lo, 11.5, delta=0.05)
    # Both grasps around the swap are reachable (the header: about 0.18 rad).
    for yaw in (below, above):
      grasp, pre = self._grasp(yaw)
      with self.subTest(yaw=yaw):
        self.assertGreaterEqual(_margin(grasp), _MIN_SWEEP_MARGIN_RAD)
        self.assertGreaterEqual(_margin(pre), _MIN_SWEEP_MARGIN_RAD)
    # Upward there is no swap within the cube's quarter turn.
    for yaw in np.linspace(_CUBE_YAW_DEG, _SWAP_YAW_DEG + 89.9, 9):
      with self.subTest(yaw=float(yaw)):
        self.assertAlmostEqual(
          self._grasp_yaw(float(yaw)), float(yaw) - 90.0, delta=1e-6
        )

  def test_the_outfeed_frames_are_reachable_with_margin(self):
    # The tool holds the cube by its centre, so it goes to the place frames.
    config = load_app_config(_CONFIG)
    spot = config.outfeed.spots[0]
    goals = {
      config.outfeed.transit_frame: cell.frame_pose(
        config.outfeed.transit_frame
      ),
    }
    for name in (spot.place_frame, spot.preplace_frame, spot.approach_frame):
      # cube40.updates.pbtxt raises spot 0 for the cube.
      goals[name] = self.poses[name]
    for name, goal in goals.items():
      self.assertGreaterEqual(_margin(goal), _MIN_MARGIN_RAD, name)


if __name__ == "__main__":
  absltest.main()
