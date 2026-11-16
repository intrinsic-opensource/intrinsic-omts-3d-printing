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

  def test_real_library_loads(self):
    targets = printed_targets.load_targets("configs/rebot/targets.yaml")
    target = printed_targets.target_for_file(targets, "test_benchy.bgcode")
    self.assertEqual(
      target.pose_estimator_id, "ai.intrinsic.test_benchy_object_on_a_table"
    )


if __name__ == "__main__":
  absltest.main()
