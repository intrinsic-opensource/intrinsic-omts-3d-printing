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

"""A's frames: the app's maths equals the research tool's."""

import math

import numpy as np
from absl.testing import absltest

from research.tools import a_frames, cell
from src.core import drop_off

_HEIGHTS = (0.01, 0.015, 0.024, 0.03, 0.045)


def _same_rotation(q, r):
  """Quaternions equal up to sign."""
  dot = sum(a * b for a, b in zip(q, r, strict=True))
  return abs(abs(dot) - 1.0) < 1e-9


def _matrix(q):
  """Rotation matrix of a quaternion (x, y, z, w)."""
  x, y, z, w = q
  return np.array(
    [
      [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
  )


def _rotation(axis, angle):
  a = np.array(axis, float) / np.linalg.norm(axis)
  k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
  return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


_AXES = (
  (1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 1, 0), (1, -1, 0), (1, 0, -1),
  (0, 1, -1), (1, 1, 1), (1, -1, 1), (-1, -1, 1), (2, -3, 1),
)  # fmt: skip
_ANGLES = (0.0, 0.3, math.pi / 2, 2.0, math.pi, math.pi - 1e-9, -2.5)


class DropOffTest(absltest.TestCase):
  def test_equals_the_research_tools_frames(self):
    for tilt, radius, bearing in ((75.0, 0.55, 130.0), (60.0, 0.5, 120.0)):
      for half_height in _HEIGHTS:
        expected = a_frames.frames(tilt, radius, bearing, half_height)
        got = drop_off.drop_off_frames(tilt, radius, bearing, half_height)
        self.assertCountEqual(got, expected)
        for name, matrix in expected.items():
          position, quaternion = got[name]
          for a, b in zip(position, matrix[:3, 3], strict=True):
            self.assertAlmostEqual(a, b, places=9, msg=f"{name} {half_height}")
          self.assertTrue(
            _same_rotation(quaternion, cell.quat(matrix[:3, :3])), name
          )

  def test_a_fixed_yaw_equals_the_research_tools_frames(self):
    for x, y in ((-0.1, -0.5), (0.3, -0.5)):
      radius, bearing = math.hypot(x, y), math.degrees(math.atan2(y, x))
      expected = a_frames.frames(75.0, radius, bearing, 0.015, yaw=-90.0)
      got = drop_off.drop_off_frames(
        75.0, radius, bearing, 0.015, yaw_degrees=-90.0
      )
      for name, matrix in expected.items():
        position, quaternion = got[name]
        for a, b in zip(position, matrix[:3, 3], strict=True):
          self.assertAlmostEqual(a, b, places=9, msg=name)
        self.assertTrue(
          _same_rotation(quaternion, cell.quat(matrix[:3, :3])), name
        )

  def test_a_yaw_of_minus_90_leans_the_tool_along_minus_y(self):
    # Independent of research/tools: the tool's approach axis (its z axis) is
    # (0, -sin t, -cos t), whatever the spot.
    for tilt in (30.0, 60.0, 75.0):
      for x in (-0.1, 0.1, 0.3):
        y = -0.5
        frames = drop_off.drop_off_frames(
          tilt,
          math.hypot(x, y),
          math.degrees(math.atan2(y, x)),
          0.015,
          yaw_degrees=-90.0,
        )
        axis = _matrix(frames["place_vise"][1])[:, 2]
        t = math.radians(tilt)
        np.testing.assert_allclose(
          axis, (0.0, -math.sin(t), -math.cos(t)), atol=1e-9
        )

  def test_a_fixed_yaw_gives_every_spot_the_same_orientation(self):
    orientations = set()
    for x in (-0.1, 0.1, 0.3):
      y = -0.5
      frames = drop_off.drop_off_frames(
        75.0,
        math.hypot(x, y),
        math.degrees(math.atan2(y, x)),
        0.015,
        yaw_degrees=-90.0,
      )
      position, quaternion = frames["place_vise"]
      self.assertAlmostEqual(position[0], x)
      self.assertAlmostEqual(position[1], y)
      orientations.add(tuple(round(v, 9) for v in quaternion))
    self.assertLen(orientations, 1)

  def test_the_committed_frames_are_the_default_parts(self):
    # configs/rebot/scene.updates.pbtxt: place_vise at the default part's rest.
    position, _ = drop_off.drop_off_frames(75.0, 0.55, 130.0, 0.015)[
      "place_vise"
    ]
    self.assertAlmostEqual(position[0], -0.3535, places=3)
    self.assertAlmostEqual(position[1], 0.4213, places=3)
    self.assertAlmostEqual(position[2], 0.015)

  def test_a_taller_part_is_set_down_higher_and_nothing_else_moves(self):
    low = drop_off.drop_off_frames(75.0, 0.55, 130.0, 0.015)
    high = drop_off.drop_off_frames(75.0, 0.55, 130.0, 0.024)
    for name in low:
      (lx, ly, lz), lq = low[name]
      (hx, hy, hz), hq = high[name]
      self.assertAlmostEqual(hz - lz, 0.009)
      self.assertAlmostEqual(hx, lx)
      self.assertAlmostEqual(hy, ly)
      self.assertEqual(hq, lq)

  def test_pre_place_backs_off_and_the_approach_is_above_it(self):
    frames = drop_off.drop_off_frames(75.0, 0.55, 130.0, 0.02)
    place, _ = frames["place_vise"]
    pre, _ = frames["pre_place_vise"]
    above, _ = frames["machine_approach"]
    back = sum((a - b) ** 2 for a, b in zip(place, pre, strict=True)) ** 0.5
    self.assertAlmostEqual(back, drop_off.PRE_PLACE_BACK)
    self.assertAlmostEqual(above[2] - pre[2], drop_off.APPROACH_UP)
    self.assertEqual(above[:2], pre[:2])

  def test_quaternion_reproduces_the_rotation_including_half_turns(self):
    # A half turn has w = 0, where the matrix's antisymmetric part vanishes and
    # with it the sign of each component.
    for axis in _AXES:
      for angle in _ANGLES:
        r = _rotation(axis, angle)
        matrix = tuple(tuple(float(v) for v in row) for row in r)
        for quat in (drop_off._quaternion(matrix), cell.quat(r)):
          msg = f"axis {axis}, angle {angle}"
          np.testing.assert_allclose(_matrix(quat), r, atol=1e-9, err_msg=msg)
          self.assertGreaterEqual(quat[3], 0.0, msg)
          self.assertAlmostEqual(float(np.linalg.norm(quat)), 1.0, msg=msg)

  def test_frames_orientation_is_the_composed_rotation_at_any_bearing(self):
    # With no tilt and a negative bearing the rotation is a half turn, and
    # `_quaternion` used to return a wrong frame for it (the signs were lost).
    down = np.diag([1.0, -1.0, -1.0])
    for tilt in (0.0, 45.0, 75.0):
      pitch = _rotation((0, 1, 0), math.radians(tilt))
      for bearing in range(-180, 181, 15):
        expected = _rotation((0, 0, 1), math.radians(bearing)) @ down @ pitch
        frames = drop_off.drop_off_frames(tilt, 0.55, float(bearing), 0.015)
        for name, (_, quaternion) in frames.items():
          np.testing.assert_allclose(
            _matrix(quaternion),
            expected,
            atol=1e-9,
            err_msg=f"{name}, tilt {tilt}, bearing {bearing}",
          )


if __name__ == "__main__":
  absltest.main()
