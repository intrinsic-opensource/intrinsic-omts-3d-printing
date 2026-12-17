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

"""Tests for research/tools/tool_io.py."""

import os
from pathlib import Path
from unittest import mock

import numpy as np
from absl.testing import absltest

from research.tools import tool_io


class ResolvePathTest(absltest.TestCase):
  def test_absolute_paths_are_kept(self):
    self.assertEqual(tool_io.resolve_path("/tmp/x.json"), Path("/tmp/x.json"))

  def test_relative_paths_use_the_bazel_working_directory(self):
    with mock.patch.dict(os.environ, {"BUILD_WORKING_DIRECTORY": "/work/dir"}):
      self.assertEqual(
        tool_io.resolve_path("calibration.json"),
        Path("/work/dir/calibration.json"),
      )

  def test_relative_paths_use_the_current_directory_outside_bazel(self):
    env = {
      k: v for k, v in os.environ.items() if k != "BUILD_WORKING_DIRECTORY"
    }
    with mock.patch.dict(os.environ, env, clear=True):
      self.assertEqual(
        tool_io.resolve_path("a/b.npy"), Path.cwd() / "a" / "b.npy"
      )


class IntrinsicsTest(absltest.TestCase):
  def test_the_file_sits_next_to_the_depth_file(self):
    self.assertEqual(
      tool_io.intrinsics_path_for(Path("/c/depth.npy")),
      Path("/c/depth.intrinsics.json"),
    )

  def test_round_trip(self):
    path = Path(self.create_tempdir().full_path) / "depth.intrinsics.json"
    k = np.array([[600.0, 0, 320], [0, 601, 180], [0, 0, 1]])
    tool_io.write_intrinsics(path, k, 640, 360, "camera x")
    k2, width, height, source = tool_io.read_intrinsics(path)
    np.testing.assert_array_equal(k2, k)
    self.assertEqual((width, height, source), (640, 360, "camera x"))

  def test_a_bad_matrix_is_refused(self):
    path = Path(self.create_tempdir().full_path) / "k.json"
    path.write_text('{"k": [[1, 2]], "width": 1, "height": 1}')
    with self.assertRaisesRegex(ValueError, "3 x 3"):
      tool_io.read_intrinsics(path)

  def test_a_missing_size_is_a_value_error_not_a_key_error(self):
    path = Path(self.create_tempdir().full_path) / "k.json"
    path.write_text('{"k": [[1, 0, 0], [0, 1, 0], [0, 0, 1]], "height": 1}')
    with self.assertRaisesRegex(ValueError, "'width'"):
      tool_io.read_intrinsics(path)
    path.write_text("{}")
    with self.assertRaisesRegex(ValueError, "'k', 'width', 'height'"):
      tool_io.read_intrinsics(path)


class ToMetresTest(absltest.TestCase):
  def test_floats_in_metres_pass_through(self):
    depth = np.full((4, 4), 0.5, np.float32)
    metres, unit = tool_io.to_metres(depth)
    self.assertEqual(unit, "m")
    np.testing.assert_allclose(metres, 0.5)

  def test_integers_are_millimetres(self):
    metres, unit = tool_io.to_metres(np.full((4, 4), 500, np.uint16))
    self.assertEqual(unit, "mm")
    np.testing.assert_allclose(metres, 0.5)

  def test_floats_that_are_far_too_large_for_metres_are_millimetres(self):
    metres, unit = tool_io.to_metres(np.full((4, 4), 800.0))
    self.assertEqual(unit, "mm")
    np.testing.assert_allclose(metres, 0.8)

  def test_zeros_and_nans_do_not_count(self):
    depth = np.array([[0.0, np.nan, 0.5], [0.5, np.inf, 0.5]])
    self.assertEqual(tool_io.to_metres(depth)[1], "m")

  def test_an_explicit_unit_with_an_implausible_result_is_refused(self):
    with self.assertRaisesRegex(ValueError, "wrong --depth_unit"):
      tool_io.to_metres(np.full((4, 4), 0.5), "mm")
    with self.assertRaisesRegex(ValueError, "wrong --depth_unit"):
      tool_io.to_metres(np.full((4, 4), 800.0), "m")

  def test_an_empty_image_is_refused(self):
    with self.assertRaisesRegex(ValueError, "no readings"):
      tool_io.to_metres(np.zeros((4, 4)))

  def test_an_unknown_unit_is_refused(self):
    with self.assertRaises(ValueError):
      tool_io.to_metres(np.ones((2, 2)), "cm")


class AssetIdsTest(absltest.TestCase):
  def test_each_object_gets_its_own_estimator(self):
    self.assertEqual(
      tool_io.estimator_id_for("ai.intrinsic.test_cuboid_40x40x40"),
      "ai.omts.test_cuboid_40x40x40_estimator",
    )
    self.assertNotEqual(
      tool_io.estimator_id_for("ai.intrinsic.test_cuboid_40x40x40"),
      tool_io.estimator_id_for("ai.omts.perception_box_140x90x50"),
    )

  def test_the_package_can_be_chosen(self):
    self.assertEqual(
      tool_io.estimator_id_for("ai.intrinsic.test_cuboid_40x40x40", "ai.omts"),
      "ai.omts.test_cuboid_40x40x40_estimator",
    )

  def test_a_bare_estimator_name_shows_the_qualified_form(self):
    with self.assertRaisesRegex(
      ValueError, "--estimator ai.omts.test_benchy_estimator"
    ):
      tool_io.estimator_asset_id("test_benchy_estimator")
    with self.assertRaisesRegex(ValueError, "--pose_estimator ai.omts.x"):
      tool_io.estimator_asset_id("x", "--pose_estimator")
    self.assertEqual(
      tool_io.estimator_asset_id("ai.omts.test_benchy_estimator"),
      ("ai.omts", "test_benchy_estimator"),
    )

  def test_split(self):
    self.assertEqual(tool_io.split_asset_id("ai.omts.x"), ("ai.omts", "x"))
    with self.assertRaises(ValueError):
      tool_io.split_asset_id("x")

  def test_the_size_in_a_name(self):
    self.assertEqual(
      tool_io.size_from_name("ai.omts.perception_box_140x90x50"),
      (0.14, 0.09, 0.05),
    )
    self.assertEqual(
      tool_io.size_from_name("ai.intrinsic.test_cuboid_40x40x40"),
      (0.04, 0.04, 0.04),
    )
    self.assertIsNone(tool_io.size_from_name("ai.intrinsic.test_benchy"))


if __name__ == "__main__":
  absltest.main()
