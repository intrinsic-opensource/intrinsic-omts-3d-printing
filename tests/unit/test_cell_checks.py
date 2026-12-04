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

import numpy as np
from absl.testing import absltest

from research.tools import cell, cell_checks, configure_cell, fill_outfeed
from src.core import outfeed


def _committed_spots():
  params = cell.parameters()
  return configure_cell._outfeed_spots(
    configure_cell.outfeed_settings_for(params)
  )


def _line(spacing: float):
  return outfeed.line_spots(5, -0.5, 0.3, spacing)


class OutfeedClearanceTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    library = cell.targets()
    self.parts = [library[n] for n in fill_outfeed.DEFAULT_PARTS]
    self.tilt = cell.app_setting("approach_tilt_degrees")

  def test_the_committed_layout_is_clear_for_compact_parts(self):
    # Parts about as wide as they are long: the circle bound is close to the
    # part. (The default 80 x 20 mm part's circle is not.)
    compact = [self.parts[i] for i in (0, 1, 2, 4)]
    self.assertEqual(
      cell_checks.check_outfeed_clearance(
        self.tilt, _committed_spots(), compact
      ),
      [],
    )

  def test_an_elongated_part_is_bounded_by_its_circle(self):
    # Reports spot 4 next to the 80 x 20 mm part at spot 3 although it filled
    # in simulation: why fill_outfeed only warns.
    problems = cell_checks.check_outfeed_clearance(
      self.tilt, _committed_spots(), self.parts
    )
    self.assertTrue(problems)
    for problem in problems:
      self.assertIn("part at spot 3", problem)

  def test_the_committed_arc_is_clear_for_compact_parts(self):
    params = cell.parameters()
    spots = configure_cell._outfeed_spots(
      configure_cell.outfeed_settings_for(params, layout="arc")
    )
    compact = [self.parts[i] for i in (0, 1, 2, 4)]
    self.assertEqual(
      cell_checks.check_outfeed_clearance(self.tilt, spots, compact), []
    )

  def test_spots_too_close_for_the_gripper_are_reported(self):
    problems = cell_checks.check_outfeed_clearance(
      self.tilt, _line(0.05), self.parts
    )
    self.assertTrue(problems)
    self.assertRegex(problems[0], r"outfeed 1 \w+: gripper .* spot 0")

  def test_the_first_part_has_nothing_to_hit(self):
    problems = cell_checks.check_outfeed_clearance(
      self.tilt, _line(0.002), self.parts[:1]
    )
    self.assertEqual(problems, [])

  def test_a_part_hits_only_the_parts_before_it(self):
    # Spot 1 is empty when spot 0's cycle runs, so only spot 1 reports.
    problems = cell_checks.check_outfeed_clearance(
      self.tilt, _line(0.05), self.parts[:2]
    )
    self.assertTrue(problems)
    for problem in problems:
      self.assertTrue(problem.startswith("outfeed 1 "), problem)

  def test_first_spot_numbers_the_spots_and_ignores_the_ones_before(self):
    problems = cell_checks.check_outfeed_clearance(
      self.tilt, _line(0.05), self.parts[:2], first_spot=3
    )
    self.assertTrue(problems)
    for problem in problems:
      self.assertTrue(problem.startswith("outfeed 4 "), problem)
      self.assertIn("spot 3", problem)

  def test_the_gap_to_a_part_is_zero_inside_and_grows_with_distance(self):
    spot = outfeed.Spot(0.0, 0.0)
    cuboid = {"size_m": [0.04, 0.04, 0.04]}
    radius = float(np.hypot(0.04, 0.04) / 2)
    inside = np.array([[0.0, 0.0, 0.01]])
    beside = np.array([[radius + 0.05, 0.0, 0.01]])
    above = np.array([[0.0, 0.0, 0.04 + 0.03]])
    self.assertEqual(cell_checks._gap_to_part(inside, spot, cuboid), 0.0)
    self.assertAlmostEqual(cell_checks._gap_to_part(beside, spot, cuboid), 0.05)
    self.assertAlmostEqual(cell_checks._gap_to_part(above, spot, cuboid), 0.03)


if __name__ == "__main__":
  absltest.main()
