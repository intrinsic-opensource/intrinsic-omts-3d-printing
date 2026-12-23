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

"""Tests for research/tools/calibrate_scene.py on synthetic scenes.

The scenes come from tests/unit/synthetic_depth.py, which shares no constants
with the tool: its own intrinsics (640 x 360, not the D415's) and its own
construction of the camera axes. So a wrong optical-to-body rotation, a sign
error or a wrong K in the tool shows up as a wrong pose here.
"""

import json
import math
import os
from unittest import mock

import numpy as np
from absl.testing import absltest

from research.tools import calibrate_scene, tool_io
from tests.unit import synthetic_depth as sd

_HEIGHT = 0.32
_WALL = 0.45


def _scene(pitch, yaw=0.0, roll=0.0, **kwargs):
  return sd.render(
    pitch, yaw, roll, height=_HEIGHT, wall_distance=_WALL, **kwargs
  )


def _calibrate(depth):
  return calibrate_scene.calibrate(depth, sd.K)


def _tilted_wall(degrees):
  """A wall normal leaning back by `degrees` from vertical."""
  a = math.radians(degrees)
  return (-math.cos(a), 0.0, math.sin(a))


def _least_squares_height(depth):
  """The table's distance from a plain least-squares fit to the ground rows:
  what the tool would give without RANSAC."""
  points, _ = calibrate_scene._strip(depth, sd.K, 0.82, 1.0, 0.3, 2.5)
  _, distance = calibrate_scene._fit(points)
  return distance


class RecoveryTest(absltest.TestCase):
  def test_recovers_poses_with_independent_intrinsics(self):
    for pitch, yaw, roll in (
      (30.0, -4.0, 1.5),
      (22.0, 20.0, -3.0),
      (26.0, -25.0, 4.0),
    ):
      with self.subTest(pitch=pitch, yaw=yaw, roll=roll):
        result = _calibrate(_scene(pitch, yaw, roll))
        self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.001)
        self.assertAlmostEqual(
          result["pitch_below_horizontal_deg"], pitch, delta=0.1
        )
        self.assertAlmostEqual(result["yaw_to_wall_deg"], yaw, delta=0.1)
        self.assertAlmostEqual(result["roll_deg"], roll, delta=0.1)
        self.assertAlmostEqual(result["wall_ground_angle_deg"], 90.0, delta=0.1)
        self.assertEmpty(calibrate_scene.check(result))

  def test_the_poses_axes_are_the_cameras(self):
    # The renderer's axes, built from the forward vector, against the tool's
    # matrices: body columns are (forward, left, up), optical columns are
    # (right, down, forward) = (-left, -up, forward).
    pitch, yaw, roll = 27.0, -12.0, 2.5
    result = _calibrate(_scene(pitch, yaw, roll))
    forward, left, up = sd.body_axes(pitch, yaw, roll)
    body = np.array(result["world_t_camera_body"]["rotation_matrix"])
    optical = np.array(result["world_t_camera_optical"]["rotation_matrix"])
    # The tool's table frame has x along the wall's normal, so it differs from
    # the renderer's world by the camera's yaw to the wall (0 here: the wall is
    # square to the world x axis).
    np.testing.assert_allclose(
      body, np.stack([forward, left, up], 1), atol=2e-3
    )
    np.testing.assert_allclose(
      optical, np.stack([-left, -up, forward], 1), atol=2e-3
    )
    self.assertEqual(
      result["world_t_camera_link"], result["world_t_camera_body"]
    )
    np.testing.assert_allclose(
      result["world_t_camera_optical"]["translation"],
      [0.0, 0.0, _HEIGHT],
      atol=1e-3,
    )

  def test_the_wall_distance_is_perpendicular_to_the_wall_at_any_yaw(self):
    for yaw in (0.0, 15.0, -30.0):
      with self.subTest(yaw=yaw):
        result = _calibrate(_scene(25.0, yaw))
        self.assertAlmostEqual(result["wall_distance_m"], _WALL, delta=0.002)

  def test_yaw_is_measured_to_the_walls_normal_not_to_world_x(self):
    # The wall is turned 10 deg about z and the camera looks along world x, so
    # the camera is 10 deg to the left of the wall's inward normal.
    turn = math.radians(10.0)
    normal = (-math.cos(turn), math.sin(turn), 0.0)
    result = _calibrate(_scene(30.0, 0.0, wall_normal=normal))
    self.assertAlmostEqual(result["yaw_to_wall_deg"], 10.0, delta=0.1)
    # With the camera yawed by -4 as well it is 6 deg.
    result = _calibrate(_scene(30.0, -4.0, wall_normal=normal))
    self.assertAlmostEqual(result["yaw_to_wall_deg"], 6.0, delta=0.1)
    # The wall passes through (0.45, 0, 0), so its distance from the camera,
    # along its own normal, is 0.45 cos 10.
    self.assertAlmostEqual(
      result["wall_distance_m"], _WALL * math.cos(turn), delta=0.002
    )

  def test_works_with_noise(self):
    result = _calibrate(_scene(30.0, -4.0, 1.5, noise_m=0.001))
    self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.002)
    self.assertAlmostEqual(
      result["pitch_below_horizontal_deg"], 30.0, delta=0.3
    )
    self.assertAlmostEqual(result["roll_deg"], 1.5, delta=0.3)
    self.assertEmpty(calibrate_scene.check(result))

  def test_missing_readings_are_ignored(self):
    depth = _scene(30.0, -4.0, 1.5)
    rng = np.random.default_rng(3)
    depth[rng.random(depth.shape) < 0.15] = np.nan
    depth[rng.random(depth.shape) < 0.10] = 0.0
    depth[rng.random(depth.shape) < 0.02] = np.inf
    result = _calibrate(depth)
    self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.001)
    self.assertAlmostEqual(
      result["pitch_below_horizontal_deg"], 30.0, delta=0.1
    )
    self.assertEmpty(calibrate_scene.check(result))

  def test_a_tilted_wall_shows_in_the_plane_angle_and_the_pose_stays_right(
    self,
  ):
    result = _calibrate(_scene(30.0, 0.0, 0.0, wall_normal=_tilted_wall(3.0)))
    self.assertAlmostEqual(result["wall_ground_angle_deg"], 87.0, delta=0.1)
    # The table gives height, pitch and roll; they do not depend on the wall.
    self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.001)
    self.assertAlmostEqual(
      result["pitch_below_horizontal_deg"], 30.0, delta=0.1
    )


class OutliersTest(absltest.TestCase):
  """The table strip holds an object: RANSAC must ignore it."""

  def test_a_big_patch_in_the_table_rows_does_not_move_the_fit(self):
    # 30 % of the table rows (the strip is rows 295..360) read 0.33 m, a box
    # top near the camera (the table there is 0.38 to 0.5 m away).
    depth = _scene(30.0, -4.0, 1.5, patches=[(295, 360, 0, 193, 0.33)])
    # The premise: plain least squares on the same image is far off, so this
    # test fails if RANSAC is replaced by it.
    self.assertGreater(abs(_least_squares_height(depth) - _HEIGHT), 0.05)
    result = _calibrate(depth)
    self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.001)
    self.assertAlmostEqual(
      result["pitch_below_horizontal_deg"], 30.0, delta=0.1
    )
    self.assertAlmostEqual(result["roll_deg"], 1.5, delta=0.1)
    self.assertAlmostEqual(result["ground_inlier_fraction"], 0.7, delta=0.05)
    # Not trusted for use, though, with 30 % of the rows off the plane.
    self.assertNotEmpty(calibrate_scene.check(result))

  def test_a_small_patch_passes_the_check(self):
    depth = _scene(30.0, -4.0, 1.5, patches=[(335, 360, 70, 110, 0.33)])
    result = _calibrate(depth)
    self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.001)
    self.assertEmpty(calibrate_scene.check(result))

  def test_a_patch_in_the_wall_rows_does_not_move_the_fit(self):
    depth = _scene(30.0, -4.0, 1.5, patches=[(0, 87, 0, 200, 0.33)])
    result = _calibrate(depth)
    self.assertAlmostEqual(result["wall_distance_m"], _WALL, delta=0.002)
    self.assertAlmostEqual(result["yaw_to_wall_deg"], -4.0, delta=0.1)


class ThresholdExperiments(absltest.TestCase):
  """The experiments behind the thresholds in calibrate_scene.py: what each
  bad scene does to the result and whether check() flags it."""

  def test_noise_up_to_two_millimetres_passes_and_five_fails(self):
    for sigma in (0.001, 0.002):
      with self.subTest(sigma=sigma):
        result = _calibrate(_scene(30.0, -4.0, 1.5, noise_m=sigma))
        self.assertEmpty(calibrate_scene.check(result))
        # The bias of the angle: about -0.08 deg at 1 mm, -0.3 at 2 mm.
        self.assertLess(abs(result["wall_ground_angle_deg"] - 90), 0.5)
    result = _calibrate(_scene(30.0, -4.0, 1.5, noise_m=0.005))
    self.assertNotEmpty(calibrate_scene.check(result))

  def test_a_wall_off_square_up_to_five_degrees_passes_with_a_note(self):
    # Only with --level_table: the user vouches that the table is level, so
    # the error is the wall's (see test_a_table_tilted_one_to_five_degrees).
    ok = _calibrate(_scene(30.0, wall_normal=_tilted_wall(0.9)))
    self.assertEmpty(calibrate_scene.check(ok))
    self.assertEmpty(calibrate_scene.notes(ok))
    self.assertEmpty(calibrate_scene.check(ok, level_table=True))
    self.assertEmpty(calibrate_scene.notes(ok, level_table=True))
    # 88.9 deg is what the D415 rig's wall measured: it must not be refused.
    for lean, angle in ((1.1, 88.9), (4.9, 85.1)):
      with self.subTest(lean=lean):
        result = _calibrate(_scene(30.0, wall_normal=_tilted_wall(lean)))
        self.assertAlmostEqual(
          result["wall_ground_angle_deg"], angle, delta=0.05
        )
        self.assertEmpty(calibrate_scene.check(result, level_table=True))
        self.assertLen(calibrate_scene.notes(result, level_table=True), 1)
        self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.001)
        self.assertAlmostEqual(
          result["pitch_below_horizontal_deg"], 30.0, delta=0.1
        )
    bad = _calibrate(_scene(30.0, wall_normal=_tilted_wall(5.5)))
    self.assertLen(calibrate_scene.check(bad, level_table=True), 1)
    self.assertEmpty(calibrate_scene.notes(bad, level_table=True))

  def test_a_table_tilted_one_to_five_degrees_is_refused(self):
    # A table rising by `tilt` towards a vertical wall, seen by a camera 30
    # deg below the true horizontal: rotated so the table is level, the wall
    # leans back by `tilt` and the camera looks 30 + tilt deg down. The pose
    # is then off by the whole tilt (the table is the pose's up), and the
    # image is the same as a leaning wall's, so without --level_table the
    # angle limit is a hard 1 deg.
    for tilt in (1.1, 3.0, 4.9):
      with self.subTest(tilt=tilt):
        result = _calibrate(_scene(30.0 + tilt, wall_normal=_tilted_wall(tilt)))
        self.assertAlmostEqual(
          result["wall_ground_angle_deg"], 90.0 - tilt, delta=0.05
        )
        self.assertAlmostEqual(
          result["pitch_below_horizontal_deg"], 30.0 + tilt, delta=0.1
        )
        problems = calibrate_scene.check(result)
        self.assertLen(problems, 1)
        self.assertIn("limit 1 deg", problems[0])
        self.assertIn("--level_table", problems[0])
        self.assertEmpty(calibrate_scene.notes(result))

  def test_a_far_wall_passes_with_noise_that_grows_with_depth(self):
    # A wall 1.2 m away with stereo noise sigma = 0.0025 z^2 (3.6 mm at
    # 1.2 m, worse than a D415's 0.0016 z^2). A fixed 3 mm tolerance keeps
    # under 60 % of the wall; the depth-scaled one keeps it, and the pose.
    rows = (0.0, 0.4)
    depth = sd.render(20.0, -4.0, 1.5, height=_HEIGHT, wall_distance=1.2)
    rng = np.random.default_rng(5)
    depth = np.where(
      depth > 0, depth + rng.normal(0, 1, depth.shape) * 0.0025 * depth**2, 0
    )
    points, _ = calibrate_scene._strip(depth, sd.K, *rows, 0.3, 2.5)
    _, _, fixed = calibrate_scene.fit_plane(points, 0.003)
    self.assertLess(fixed.mean(), calibrate_scene.MIN_INLIER_FRACTION)
    result = calibrate_scene.calibrate(depth, sd.K, wall_rows=rows)
    self.assertEmpty(calibrate_scene.check(result))
    self.assertAlmostEqual(result["wall_distance_m"], 1.2, delta=0.003)
    self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.002)
    self.assertAlmostEqual(
      result["pitch_below_horizontal_deg"], 20.0, delta=0.2
    )

  def test_the_tolerance_grows_with_the_square_of_the_depth(self):
    points = np.array([[0.0, 0.0, z] for z in (0.4, 0.79, 1.2, 2.0)])
    np.testing.assert_allclose(
      calibrate_scene.point_tolerance(points),
      [0.003, 0.003, 3 * 0.0016 * 1.44, 3 * 0.0016 * 4.0],
      atol=1e-5,
    )

  def test_a_low_pitched_camera_needs_a_narrower_wall_strip(self):
    # The D415 rig's geometry: 0.324 m up, 29.6 deg down. With the wall 1 m
    # away the default upper half holds the table too; --wall_rows 0 0.2 is
    # the wall only.
    depth = sd.render(29.6, height=0.324, wall_distance=1.0)
    result = _calibrate(depth)
    self.assertLess(result["wall_inlier_fraction"], 0.7)
    self.assertTrue(
      any("--wall_rows" in p for p in calibrate_scene.check(result))
    )
    narrow = calibrate_scene.calibrate(depth, sd.K, wall_rows=(0.0, 0.2))
    self.assertEmpty(calibrate_scene.check(narrow))
    self.assertAlmostEqual(narrow["height_m"], 0.324, delta=0.001)

  def test_slabs_in_the_table_rows(self):
    # A slab over half of the strip, 3 to 20 mm tall. Up to 8 mm it is not
    # detected, and costs at most 7 mm of height and 1.4 deg of roll; from
    # 10 mm it is.
    for top, flagged in ((0.003, False), (0.008, False), (0.012, True)):
      with self.subTest(top=top):
        depth = _scene(30.0, -4.0, 1.5, slabs=[(-5, 5, -5, 0.0, top)])
        result = _calibrate(depth)
        self.assertEqual(bool(calibrate_scene.check(result)), flagged)
        if not flagged:
          self.assertLess(abs(result["height_m"] - _HEIGHT), 0.0075)
          self.assertLess(abs(result["roll_deg"] - 1.5), 1.5)

  def test_a_thick_slab_over_the_whole_strip_is_not_detected(self):
    # Known limit: the table's plane is then the slab's top, 10 mm too high.
    result = _calibrate(_scene(30.0, 0.0, 0.0, slabs=[(-5, 5, -5, 5, 0.010)]))
    self.assertAlmostEqual(result["height_m"], _HEIGHT - 0.010, delta=0.001)
    self.assertEmpty(calibrate_scene.check(result))


class FailureTest(absltest.TestCase):
  def test_no_wall_is_flagged(self):
    # The wall rows then see the table: the planes are about 0 deg apart.
    result = _calibrate(_scene(30.0, has_wall=False))
    self.assertLess(result["wall_ground_angle_deg"], 5.0)
    self.assertNotEmpty(calibrate_scene.check(result))

  def test_a_wrong_pitch_is_flagged(self):
    # Aimed too far down, the upper rows still see the table.
    for pitch in (10.0, 55.0):
      with self.subTest(pitch=pitch):
        result = _calibrate(_scene(pitch))
        self.assertNotEmpty(calibrate_scene.check(result))

  def test_too_few_readings_is_flagged(self):
    result = _calibrate(_scene(30.0, dropout=0.85))
    self.assertTrue(
      any("have a depth reading" in p for p in calibrate_scene.check(result))
    )

  def test_an_empty_image_raises(self):
    with self.assertRaises(ValueError):
      _calibrate(np.zeros((360, 640)))


class MainTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.dir = self.create_tempdir().full_path
    self.out = os.path.join(self.dir, "out", "calibration.json")
    os.makedirs(os.path.dirname(self.out))

  def _save(self, depth, name="depth", intrinsics=True, dtype=None):
    path = os.path.join(self.dir, f"{name}.npy")
    np.save(path, depth if dtype is None else depth.astype(dtype))
    if intrinsics:
      tool_io.write_intrinsics(
        tool_io.intrinsics_path_for(tool_io.resolve_path(path)),
        sd.K,
        depth.shape[1],
        depth.shape[0],
        "test camera",
      )
    return path

  def test_writes_the_documented_json(self):
    path = self._save(_scene(30.0, -4.0, 1.5))
    self.assertEqual(
      calibrate_scene.main(["--depth_npy", path, "--out", self.out]), 0
    )
    result = json.loads(open(self.out).read())
    self.assertCountEqual(
      result,
      [
        "schema_version", "height_m", "wall_distance_m",
        "pitch_below_horizontal_deg", "roll_deg", "yaw_to_wall_deg",
        "wall_ground_angle_deg", "wall_inliers", "ground_inliers",
        "wall_inlier_fraction", "ground_inlier_fraction",
        "wall_valid_fraction", "ground_valid_fraction", "wall_rms_m",
        "ground_rms_m", "up_in_optical", "wall_normal_in_optical",
        "camera_position", "world_t_camera_body", "world_t_camera_optical",
        "world_t_camera_link", "intrinsics", "depth_unit_assumed",
        "problems", "notes", "forced",
      ],
    )  # fmt: skip
    self.assertEqual(result["schema_version"], 2)
    self.assertEqual(result["depth_unit_assumed"], "m")
    self.assertEqual(result["problems"], [])
    self.assertEqual(result["notes"], [])
    self.assertFalse(result["forced"])
    self.assertEqual(
      result["intrinsics"]["source"].endswith("(test camera)"), True
    )
    self.assertEqual(result["intrinsics"]["width"], 640)
    for key in ("world_t_camera_body", "world_t_camera_optical"):
      self.assertCountEqual(result[key], ["translation", "rotation_matrix"])
      rot = np.array(result[key]["rotation_matrix"])
      np.testing.assert_allclose(rot @ rot.T, np.eye(3), atol=1e-9)
      self.assertAlmostEqual(np.linalg.det(rot), 1.0)
    self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.001)

  def test_a_leaning_wall_is_written_with_a_note(self):
    path = self._save(_scene(30.0, wall_normal=_tilted_wall(1.1)))
    self.assertEqual(
      calibrate_scene.main(
        ["--depth_npy", path, "--out", self.out, "--level_table"]
      ),
      0,
    )
    result = json.loads(open(self.out).read())
    self.assertEqual(result["problems"], [])
    self.assertLen(result["notes"], 1)

  def test_a_leaning_wall_without_level_table_is_refused(self):
    # It could be a sloping table: nothing is written.
    path = self._save(_scene(30.0, wall_normal=_tilted_wall(1.1)))
    self.assertEqual(
      calibrate_scene.main(["--depth_npy", path, "--out", self.out]), 1
    )
    self.assertFalse(os.path.exists(self.out))

  def test_a_bad_scene_exits_non_zero_and_writes_nothing(self):
    path = self._save(_scene(30.0, has_wall=False))
    self.assertEqual(
      calibrate_scene.main(["--depth_npy", path, "--out", self.out]), 1
    )
    self.assertFalse(os.path.exists(self.out))

  def test_force_writes_a_bad_scene_and_records_the_problems(self):
    path = self._save(_scene(30.0, has_wall=False))
    self.assertEqual(
      calibrate_scene.main(["--depth_npy", path, "--out", self.out, "--force"]),
      0,
    )
    result = json.loads(open(self.out).read())
    self.assertTrue(result["forced"])
    self.assertNotEmpty(result["problems"])

  def test_millimetres_are_converted(self):
    depth = _scene(30.0, -4.0, 1.5)
    path = self._save(depth * 1000.0, dtype=np.uint16)
    self.assertEqual(
      calibrate_scene.main(["--depth_npy", path, "--out", self.out]), 0
    )
    result = json.loads(open(self.out).read())
    self.assertEqual(result["depth_unit_assumed"], "mm")
    self.assertAlmostEqual(result["height_m"], _HEIGHT, delta=0.002)

  def test_a_wrong_unit_fails_loudly(self):
    path = self._save(_scene(30.0, -4.0, 1.5))
    self.assertEqual(
      calibrate_scene.main(
        ["--depth_npy", path, "--out", self.out, "--depth_unit", "mm"]
      ),
      1,
    )
    self.assertFalse(os.path.exists(self.out))

  def test_a_float_image_in_millimetres_is_detected(self):
    path = self._save(_scene(30.0, -4.0, 1.5) * 1000.0)
    self.assertEqual(
      calibrate_scene.main(["--depth_npy", path, "--out", self.out]), 0
    )
    self.assertEqual(
      json.loads(open(self.out).read())["depth_unit_assumed"], "mm"
    )

  def test_no_intrinsics_is_an_error_not_a_silent_default(self):
    path = self._save(_scene(30.0), intrinsics=False)
    with self.assertRaisesRegex(SystemExit, "no camera intrinsics"):
      calibrate_scene.main(["--depth_npy", path, "--out", self.out])

  def test_a_size_mismatch_is_refused(self):
    # A 320 x 180 image with the 640 x 360 intrinsics.
    depth = _scene(30.0)[::2, ::2]
    path = self._save(depth, intrinsics=False)
    json_path = tool_io.intrinsics_path_for(tool_io.resolve_path(path))
    tool_io.write_intrinsics(json_path, sd.K, 640, 360, "full size")
    with self.assertRaisesRegex(SystemExit, "320 x 180.*640 x 360"):
      calibrate_scene.main(["--depth_npy", path, "--out", self.out])

  def test_the_sim_d415_intrinsics_must_match_the_size_too(self):
    path = self._save(_scene(30.0), intrinsics=False)
    with self.assertRaisesRegex(SystemExit, "640 x 360.*1280 x 720"):
      calibrate_scene.main(
        ["--depth_npy", path, "--out", self.out, "--intrinsics", "sim_d415"]
      )

  def test_relative_paths_are_taken_from_the_callers_directory(self):
    self._save(_scene(30.0, -4.0, 1.5))
    # `bazel run` starts in the runfiles tree and says where the user was.
    with mock.patch.dict(os.environ, {"BUILD_WORKING_DIRECTORY": self.dir}):
      self.assertEqual(
        calibrate_scene.main(
          ["--depth_npy", "depth.npy", "--out", "result.json"]
        ),
        0,
      )
    self.assertTrue(os.path.exists(os.path.join(self.dir, "result.json")))


if __name__ == "__main__":
  absltest.main()
