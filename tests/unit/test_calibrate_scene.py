# Copyright 2026 Intrinsic Innovation LLC
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for research/tools/calibrate_scene.py on a synthetic scene."""

import math

import numpy as np
from absl.testing import absltest

from research.tools import calibrate_scene

_K = calibrate_scene._D415_1280X720
_HEIGHT = 0.32
_WALL = 0.45


def _scene(pitch_deg: float, yaw_deg: float = 0.0, roll_deg: float = 0.0):
  """A depth image of a table (z = 0) and a wall (x = _WALL) seen from a camera
  _HEIGHT above the origin, pitched, yawed and rolled as given."""
  pitch, yaw, roll = (math.radians(a) for a in (pitch_deg, yaw_deg, roll_deg))
  rz = np.array(
    [
      [math.cos(yaw), -math.sin(yaw), 0],
      [math.sin(yaw), math.cos(yaw), 0],
      [0, 0, 1],
    ]
  )
  ry = np.array(
    [
      [math.cos(pitch), 0, math.sin(pitch)],
      [0, 1, 0],
      [-math.sin(pitch), 0, math.cos(pitch)],
    ]
  )
  rx = np.array(
    [
      [1, 0, 0],
      [0, math.cos(roll), -math.sin(roll)],
      [0, math.sin(roll), math.cos(roll)],
    ]
  )
  world_from_link = rz @ ry @ rx
  world_from_optical = world_from_link @ calibrate_scene._BODY_FROM_OPTICAL
  v, u = np.mgrid[0:720, 0:1280]
  rays = np.stack(
    [
      (u - _K[0, 2]) / _K[0, 0],
      (v - _K[1, 2]) / _K[1, 1],
      np.ones_like(u, float),
    ],
    axis=-1,
  )
  rays_w = rays @ world_from_optical.T
  origin = np.array([0.0, 0.0, _HEIGHT])
  depth = np.full(u.shape, np.inf)
  with np.errstate(divide="ignore", invalid="ignore"):
    t_ground = -origin[2] / rays_w[..., 2]
    t_wall = (_WALL - origin[0]) / rays_w[..., 0]
  for t in (t_ground, t_wall):
    ok = np.isfinite(t) & (t > 0)
    depth = np.where(ok & (t < depth), t, depth)
  return np.where(np.isfinite(depth), depth, 0.0)


class CalibrateCameraTest(absltest.TestCase):
  def test_recovers_a_posed_camera(self):
    result = calibrate_scene.calibrate(_scene(30.0, -4.0, 1.5), _K)
    self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.002)
    self.assertAlmostEqual(
      result["pitch_below_horizontal_deg"], 30.0, delta=0.3
    )
    self.assertAlmostEqual(result["yaw_to_wall_deg"], -4.0, delta=0.3)
    self.assertAlmostEqual(result["roll_deg"], 1.5, delta=0.3)
    self.assertAlmostEqual(result["wall_ground_angle_deg"], 90.0, delta=0.3)

  def test_the_wall_distance_is_perpendicular_to_the_wall(self):
    result = calibrate_scene.calibrate(_scene(25.0), _K)
    self.assertAlmostEqual(result["wall_distance_m"], _WALL, delta=0.002)

  def test_an_object_on_the_table_is_ignored(self):
    depth = _scene(30.0)
    depth[600:700, 500:700] = 0.40  # a box in the table strip
    result = calibrate_scene.calibrate(depth, _K)
    self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.003)
    self.assertAlmostEqual(
      result["pitch_below_horizontal_deg"], 30.0, delta=0.5
    )


if __name__ == "__main__":
  absltest.main()
