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

"""Tests for research/tools/box_pose.py and estimate_box's pure functions."""

import math

import numpy as np
from absl.testing import absltest

from research.tools import box_pose, estimate_box
from tests.unit import synthetic_depth as sd


def _rz(deg):
  c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
  return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _rx(deg):
  c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
  return np.array([[1.0, 0, 0], [0, c, -s], [0, s, c]])


def _camera_in_table(pitch, yaw=0.0, roll=0.0):
  """The optical frame's rotation in the table frame, from the renderer's
  independent construction: columns (right, down, forward) = (-left, -up,
  forward)."""
  forward, left, up = sd.body_axes(pitch, yaw, roll)
  return np.stack([-left, -up, forward], axis=1)


class QuaternionTest(absltest.TestCase):
  def test_known_rotation(self):
    # 90 deg about z: x -> y.
    r = box_pose.quaternion_matrix(
      0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)
    )
    np.testing.assert_allclose(r @ [1, 0, 0], [0, 1, 0], atol=1e-12)

  def test_matrix_and_back(self):
    for r in (_rz(33), _rz(120) @ _rx(40), _rx(179.0), np.eye(3)):
      q = box_pose.matrix_quaternion(r)
      np.testing.assert_allclose(box_pose.quaternion_matrix(*q), r, atol=1e-12)
      self.assertGreaterEqual(q[3], 0)

  def test_yaw_quaternion(self):
    q = box_pose.yaw_quaternion(47.6)
    np.testing.assert_allclose(
      box_pose.quaternion_matrix(*q), _rz(47.6), atol=1e-12
    )

  def test_zero_quaternion_is_refused(self):
    with self.assertRaises(ValueError):
      box_pose.quaternion_matrix(0, 0, 0, 0)


class HeadingTest(absltest.TestCase):
  def test_heading_about_the_table_normal(self):
    np.testing.assert_allclose(box_pose.heading_deg(_rz(30)), 30.0)
    np.testing.assert_allclose(box_pose.heading_deg(_rz(-30)), 330.0)

  def test_a_cube_heading_is_modulo_90_only_with_symmetry(self):
    self.assertAlmostEqual(box_pose.heading_deg(_rz(137), symmetry=4), 47.0)
    self.assertAlmostEqual(box_pose.heading_deg(_rz(137)), 137.0)
    self.assertAlmostEqual(box_pose.heading_deg(_rz(137), symmetry=2), 137.0)
    self.assertAlmostEqual(box_pose.heading_deg(_rz(200), symmetry=2), 20.0)

  def test_tilt(self):
    self.assertAlmostEqual(box_pose.tilt_deg(_rz(50)), 0.0, places=6)
    self.assertAlmostEqual(box_pose.tilt_deg(_rz(50) @ _rx(7)), 7.0, places=6)

  def test_the_camera_azimuth_differs_from_the_heading_when_pitched(self):
    # An object turned 30 deg about the table normal, seen by a camera pitched
    # 30 deg down. Its x axis, v = (cos 30, sin 30, 0) in the table, is
    # (right, down, forward) = (-sin 30, -sin 30 cos 30, cos 30 cos 30) in the
    # camera, so the azimuth in the camera's x-z plane is atan2(-0.5, 0.75)
    # = -33.7 deg: 3.7 deg off the true 30 deg to the left.
    table_r_cam = _camera_in_table(30.0)
    cam_r_obj = table_r_cam.T @ _rz(30.0)
    self.assertAlmostEqual(
      box_pose.heading_deg(table_r_cam @ cam_r_obj), 30.0, places=6
    )
    expected = math.degrees(math.atan2(-0.5, 0.75)) % 360.0
    self.assertAlmostEqual(
      box_pose.camera_axis_azimuth_deg(cam_r_obj), expected, places=6
    )
    self.assertAlmostEqual(expected, 326.31, places=2)


class StatisticsTest(absltest.TestCase):
  def test_one_pose_has_no_spread(self):
    stats = box_pose.pose_statistics([_rz(10)], [np.array([1.0, 2, 3])])
    self.assertEqual(stats["count"], 1)
    self.assertEqual(stats["max_pairwise_rotation_deg"], 0.0)
    self.assertEqual(stats["std_translation"], [0.0, 0.0, 0.0])

  def test_spread_of_repeats(self):
    rots = [_rz(10), _rz(12), _rz(9)]
    ts = [
      np.array([0.0, 0, 1]),
      np.array([0.002, 0, 1]),
      np.array([0, 0, 1.004]),
    ]
    stats = box_pose.pose_statistics(rots, ts)
    self.assertAlmostEqual(stats["max_pairwise_rotation_deg"], 3.0, places=6)
    self.assertAlmostEqual(stats["range_translation"][0], 0.002)
    self.assertAlmostEqual(stats["range_translation"][2], 0.004)
    self.assertAlmostEqual(stats["mean_translation"][2], 1.004 / 3 + 2 / 3)
    np.testing.assert_allclose(
      stats["mean_rotation"], _rz(10.333333333), atol=1e-3
    )

  def test_symmetric_copies_of_a_cube_are_one_pose(self):
    # FoundationPose's repeats of one cube (the D415 rig): 47.6, -42.1 and
    # 47.9 deg are the same cube modulo 90, seen from a pitched camera.
    tilt = _rx(-120.0)
    rots = [tilt @ _rz(a) for a in (47.6, -42.1, 47.9)]
    ts = [np.zeros(3)] * 3
    raw = box_pose.pose_statistics(rots, ts)
    self.assertGreater(raw["max_pairwise_rotation_deg"], 89.0)
    stats = box_pose.pose_statistics(rots, ts, symmetry=4)
    self.assertAlmostEqual(stats["max_pairwise_rotation_deg"], 0.3, places=6)
    np.testing.assert_allclose(
      stats["mean_rotation"], tilt @ _rz(47.8), atol=1e-3
    )

  def test_nearest_symmetric_picks_the_copy_nearest_the_reference(self):
    np.testing.assert_allclose(
      box_pose.nearest_symmetric(_rz(-42.1), _rz(47.6), 4),
      _rz(47.9),
      atol=1e-12,
    )
    # A box with unequal sides only turns by 180.
    np.testing.assert_allclose(
      box_pose.nearest_symmetric(_rz(-42.1), _rz(47.6), 2),
      _rz(-42.1),
      atol=1e-12,
    )
    np.testing.assert_allclose(
      box_pose.nearest_symmetric(_rz(-132.0), _rz(47.6), 2),
      _rz(48.0),
      atol=1e-12,
    )
    self.assertAlmostEqual(
      box_pose.symmetric_angle_deg(_rz(89.5), _rz(0.5), 4), 1.0, places=6
    )
    with self.assertRaises(ValueError):
      box_pose.nearest_symmetric(_rz(0), _rz(0), 0)

  def test_mean_rotation_is_a_rotation(self):
    mean = box_pose.mean_rotation([_rz(10) @ _rx(5), _rz(14) @ _rx(-3)])
    np.testing.assert_allclose(mean @ mean.T, np.eye(3), atol=1e-12)
    self.assertAlmostEqual(np.linalg.det(mean), 1.0)

  def test_circular_statistics_wrap(self):
    mean, deviation = box_pose.circular_stats_deg([359.0, 1.0, 0.0])
    self.assertAlmostEqual(min(mean, 360 - mean), 0.0, places=6)
    self.assertAlmostEqual(deviation, 1.0, places=6)
    # A cube's headings at 89.5 and 0.5 are one degree apart modulo 90.
    mean, deviation = box_pose.circular_stats_deg([89.5, 0.5], 90.0)
    self.assertAlmostEqual(deviation, 0.5, places=6)

  def test_inconsistent_input_is_refused(self):
    with self.assertRaises(ValueError):
      box_pose.pose_statistics([], [])


class CalibrationTest(absltest.TestCase):
  def test_the_optical_pose_is_read(self):
    r = _camera_in_table(30.0, 5.0, 1.0)
    pose = {"rotation_matrix": r.tolist(), "translation": [0, 0, 0.3]}
    rot, t = box_pose.table_from_optical({"world_t_camera_optical": pose})
    np.testing.assert_allclose(rot, r)
    np.testing.assert_allclose(t, [0, 0, 0.3])

  def test_an_old_file_has_only_the_body_frame(self):
    forward, left, up = sd.body_axes(30.0, 5.0, 1.0)
    body = {
      "rotation_matrix": np.stack([forward, left, up], 1).tolist(),
      "translation": [0, 0, 0.3],
    }
    rot, _ = box_pose.table_from_optical({"world_t_camera_link": body})
    np.testing.assert_allclose(
      rot, _camera_in_table(30.0, 5.0, 1.0), atol=1e-12
    )

  def test_other_json_is_refused(self):
    with self.assertRaises(ValueError):
      box_pose.table_from_optical({"translation": [0, 0, 0]})


class EstimateBoxFunctionsTest(absltest.TestCase):
  def test_size_comes_from_the_object_name_or_the_flag(self):
    self.assertEqual(
      estimate_box.resolve_size(None, "ai.intrinsic.test_cuboid_40x40x40"),
      (0.04, 0.04, 0.04),
    )
    self.assertEqual(
      estimate_box.resolve_size("0.1,0.2,0.3", "ai.intrinsic.test_benchy"),
      (0.1, 0.2, 0.3),
    )

  def test_size_is_required_when_the_name_has_none(self):
    with self.assertRaisesRegex(ValueError, "--size is needed"):
      estimate_box.resolve_size(None, "ai.intrinsic.test_benchy")

  def test_a_bad_size_is_refused(self):
    for text in ("0.1,0.2", "a,b,c", "0.1,0,0.3", "-1,1,1"):
      with self.subTest(text=text), self.assertRaises(ValueError):
        estimate_box.parse_size(text)

  def test_describe_without_calibration_says_camera_frame(self):
    line = estimate_box.describe(np.eye(3), [0.0, 0.0, 0.5])
    self.assertIn("camera-frame azimuth", line)
    self.assertIn("NOT a heading", line)
    self.assertNotIn("tilt", line)

  def test_describe_with_calibration_gives_the_true_heading(self):
    table_r = _camera_in_table(30.0)
    table_t = np.array([0.0, 0.0, 0.32])
    cam_r_obj = table_r.T @ _rz(47.0)
    # The object sits 0.1 m ahead on the table: in the camera frame, compute it.
    position = np.array([0.1, -0.05, 0.02])
    cam_t = table_r.T @ (position - table_t)
    line = estimate_box.describe(cam_r_obj, cam_t, (table_r, table_t), 4)
    self.assertIn("heading  47.0 deg (mod 90)", line)
    self.assertIn("x +0.1000 y -0.0500 z 0.0200", line)
    self.assertIn("tilt  0.0 deg", line)

  def test_a_cube_is_modulo_90_only_with_symmetry(self):
    table_r = _camera_in_table(30.0)
    cam_r_obj = table_r.T @ _rz(137.0)
    kwargs = {"table": (table_r, np.zeros(3))}
    self.assertIn(
      "heading  47.0 deg (mod 90)",
      estimate_box.describe(cam_r_obj, np.zeros(3), symmetry=4, **kwargs),
    )
    self.assertIn(
      "heading 137.0 deg (mod 360)",
      estimate_box.describe(cam_r_obj, np.zeros(3), **kwargs),
    )

  def test_summarise_gives_heading_spread_in_the_table_frame(self):
    table_r = _camera_in_table(30.0)
    poses = [
      (table_r.T @ _rz(a), np.array([0.0, 0.0, 0.4]) + i * 0.001)
      for i, a in enumerate((46.0, 47.0, 48.0))
    ]
    stats = estimate_box.summarise(poses, (table_r, np.zeros(3)), 4)
    self.assertAlmostEqual(stats["heading_deg"]["mean"], 47.0, places=6)
    self.assertAlmostEqual(stats["heading_deg"]["max_deviation"], 1.0, places=6)
    self.assertAlmostEqual(stats["max_pairwise_rotation_deg"], 2.0, places=6)
    lines = estimate_box.format_summary(stats)
    self.assertTrue(any("heading 47.00" in line for line in lines))

  def test_summarise_unwraps_symmetric_copies(self):
    table_r = _camera_in_table(30.0)
    poses = [
      (table_r.T @ _rz(a), np.array([0.0, 0.0, 0.4]))
      for a in (47.6, -42.1, 47.9)
    ]
    stats = estimate_box.summarise(poses, (table_r, np.zeros(3)), 4)
    self.assertAlmostEqual(stats["max_pairwise_rotation_deg"], 0.3, places=6)
    mean = table_r @ np.asarray(stats["mean_rotation"])
    self.assertAlmostEqual(box_pose.heading_deg(mean, 4), 47.8, places=3)

  def test_summarise_without_calibration_uses_the_camera_azimuth(self):
    stats = estimate_box.summarise([(np.eye(3), np.zeros(3))], None, 1)
    self.assertIn("camera_azimuth_deg", stats)
    self.assertNotIn("heading_deg", stats)


if __name__ == "__main__":
  absltest.main()
