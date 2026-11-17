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

"""Flattening PrusaSlicer vendor presets for the command line."""

from absl.testing import absltest

from research.tools import slice_part

_BUNDLE = """
# a comment
[printer:*common*]
bed_shape = 0x0,250x0,250x220,0x220
binary_gcode = 0
nozzle_diameter = 0.4

[printer:Base]
inherits = *common*
binary_gcode = 1
compatible_printers_condition = nonsense

[printer:Child]
inherits = Base
nozzle_diameter = 0.6
alias = child

[print:Mixed]
inherits = Left; Right
speed = 30

[print:Left]
speed = 10
infill = 5

[print:Right]
speed = 20
walls = 3

[print:Loop A]
inherits = Loop B
[print:Loop B]
inherits = Loop A
"""


class SliceTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.sections = slice_part.parse_bundle(_BUNDLE)

  def test_parent_values_are_inherited_and_the_child_overrides_them(self):
    child = slice_part.flatten(self.sections, "printer:Child")
    self.assertEqual(child["bed_shape"], "0x0,250x0,250x220,0x220")
    self.assertEqual(child["binary_gcode"], "1")  # Base over *common*
    self.assertEqual(child["nozzle_diameter"], "0.6")  # Child over *common*

  def test_keys_that_select_presets_are_dropped(self):
    child = slice_part.flatten(self.sections, "printer:Child")
    self.assertNotIn("inherits", child)
    self.assertNotIn("alias", child)
    self.assertNotIn("compatible_printers_condition", child)

  def test_later_parents_override_earlier_ones_and_the_child_overrides_both(
    self,
  ):
    mixed = slice_part.flatten(self.sections, "print:Mixed")
    self.assertEqual(mixed["speed"], "30")
    self.assertEqual(mixed["infill"], "5")
    self.assertEqual(mixed["walls"], "3")
    # Without its own `speed`, the later parent wins.
    sections = {**self.sections, "print:Mixed": {"inherits": "Left; Right"}}
    self.assertEqual(slice_part.flatten(sections, "print:Mixed")["speed"], "20")

  def test_a_missing_preset_and_a_cycle_fail(self):
    with self.assertRaisesRegex(KeyError, "no preset"):
      slice_part.flatten(self.sections, "printer:Nope")
    with self.assertRaisesRegex(ValueError, "cycle"):
      slice_part.flatten(self.sections, "print:Loop A")


if __name__ == "__main__":
  absltest.main()
