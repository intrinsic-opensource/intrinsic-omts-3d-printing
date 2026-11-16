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

"""Unit tests for mapping a printed file to a target."""

from absl.testing import absltest

from src.core import printed_targets
from src.core.config import PrinterConfig, load_app_config

_TARGETS = {
  "test_benchy": {
    "size_m": [0.0595, 0.031, 0.048],
    "pose_estimator_id": "ai.intrinsic.test_benchy_object_on_a_table",
    "confidence_threshold": 0.25,
  },
  "test_cylinder_30x60": {
    "size_m": [0.03, 0.03, 0.06],
    "lying": True,
    "prusalink_file": "pencil",
    "pose_estimator_id": "ai.intrinsic.cyl",
    "confidence_threshold": 0.25,
  },
}


class PrintedTargetsTest(absltest.TestCase):
  def test_matches_the_target_name_without_extension(self):
    for name in (
      "test_benchy.bgcode",
      "Test_Benchy.GCODE",
      "a/test_benchy.gco",
    ):
      target = printed_targets.target_for_file(_TARGETS, name)
      self.assertEqual(target.name, "test_benchy")
    self.assertEqual(target.size_m, (0.0595, 0.031, 0.048))
    self.assertFalse(target.lying)

  def test_prusalink_file_overrides_the_name(self):
    target = printed_targets.target_for_file(_TARGETS, "pencil.bgcode")
    self.assertEqual(target.name, "test_cylinder_30x60")
    self.assertTrue(target.lying)
    with self.assertRaises(printed_targets.UnknownPrintedFileError):
      printed_targets.target_for_file(_TARGETS, "test_cylinder_30x60.bgcode")

  def test_file_pattern_matches_what_the_mapping_matches(self):
    import re

    pattern = re.compile(printed_targets.file_pattern("test_benchy"))
    for name in (
      "test_benchy.bgcode",
      "a/Test_Benchy.GCODE",
      "x/y/test_benchy.gco",
    ):
      self.assertTrue(pattern.search(name), name)
      self.assertEqual(
        printed_targets.target_for_file(_TARGETS, name).name, "test_benchy"
      )
    for name in (
      "test_benchy2.bgcode",
      "my_test_benchy.bgcode",
      "test_benchy.stl",
    ):
      self.assertFalse(pattern.search(name), name)

  def test_cel_string_doubles_backslashes_and_escapes_quotes(self):
    self.assertEqual(printed_targets.cel_string(r"a\.b"), r"'a\\.b'")
    self.assertEqual(printed_targets.cel_string("it's"), r"'it\'s'")
    self.assertEqual(
      printed_targets.cel_string(printed_targets.file_pattern("x")),
      r"'(?i)^(.*/)?x\\.(b?gcode|gco)$'",
    )

  def test_unknown_or_empty_file_fails(self):
    for name in ("warrior.bgcode", "", "  .bgcode"):
      with self.assertRaises(printed_targets.UnknownPrintedFileError):
        printed_targets.target_for_file(_TARGETS, name)

  def test_ambiguous_file_fails(self):
    targets = {
      "a": {**_TARGETS["test_benchy"], "prusalink_file": "x"},
      "b": {**_TARGETS["test_benchy"], "prusalink_file": "X"},
    }
    with self.assertRaises(printed_targets.UnknownPrintedFileError):
      printed_targets.target_for_file(targets, "x.gcode")

  def test_config_for_target_changes_only_the_ids_that_follow_the_part(self):
    config = load_app_config("configs/rebot/app_config.yaml")
    target = printed_targets.target_for_file(_TARGETS, "test_benchy.bgcode")
    new = printed_targets.config_for_target(config, target)
    self.assertEqual(
      new.vision.pose_estimator_id, "ai.intrinsic.test_benchy_object_on_a_table"
    )
    self.assertEqual(new.vision.scene_object_id, "ai.intrinsic.test_benchy")
    self.assertEqual(new.cycle.workpiece_id, "test_benchy")
    self.assertEqual(new.cycle.return_shift, config.cycle.return_shift)
    self.assertEqual(new.frames, config.frames)
    self.assertEqual(config.cycle.workpiece_id, "rebot_printed_part")

  def test_bed_pose_follows_the_printer_and_the_part_height(self):
    config = PrinterConfig(bed_top_in_printer=(0.1, 0.2, 0.3))
    # The printer turned +90 degrees about z and moved to (0.5, 0, 0).
    world_t_printer = [
      [0.0, -1.0, 0.0, 0.5],
      [1.0, 0.0, 0.0, 0.0],
      [0.0, 0.0, 1.0, 0.0],
      [0.0, 0.0, 0.0, 1.0],
    ]
    benchy = printed_targets.target_for_file(_TARGETS, "test_benchy.bgcode")
    (x, y, z), q = printed_targets.bed_pose(world_t_printer, config, benchy)
    self.assertAlmostEqual(x, 0.3)
    self.assertAlmostEqual(y, 0.1)
    self.assertAlmostEqual(z, 0.3 + 0.048 / 2)
    self.assertEqual(q, (0.0, 0.0, 0.0, 1.0))

  def test_a_lying_part_rests_on_its_side(self):
    config = PrinterConfig(bed_top_in_printer=(0.0, 0.0, 0.1))
    identity = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    cylinder = printed_targets.target_for_file(_TARGETS, "pencil.bgcode")
    (_, _, z), q = printed_targets.bed_pose(identity, config, cylinder)
    self.assertAlmostEqual(z, 0.1 + 0.03 / 2)  # half the width, not the length
    self.assertAlmostEqual(q[1], 0.5**0.5)
    self.assertAlmostEqual(q[3], 0.5**0.5)

  def test_parking_poses_form_a_row_on_the_ground(self):
    config = PrinterConfig(parking_x=-1.0, parking_y0=-0.5, parking_dy=0.25)
    benchy = printed_targets.target_for_file(_TARGETS, "test_benchy.bgcode")
    self.assertEqual(
      printed_targets.parking_pose(0, benchy, config)[0], (-1.0, -0.5, 0.024)
    )
    self.assertEqual(
      printed_targets.parking_pose(2, benchy, config)[0], (-1.0, 0.0, 0.024)
    )

  def test_real_library_loads(self):
    targets = printed_targets.load_targets("configs/rebot/targets.yaml")
    target = printed_targets.target_for_file(targets, "test_benchy.bgcode")
    self.assertEqual(
      target.pose_estimator_id, "ai.intrinsic.test_benchy_object_on_a_table"
    )


if __name__ == "__main__":
  absltest.main()
