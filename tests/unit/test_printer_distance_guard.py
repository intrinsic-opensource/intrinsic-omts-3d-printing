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

"""The warning for applying a printer distance to a cell whose printer is
elsewhere (configure_cell --apply, fill_outfeed)."""

import io
from unittest import mock

from absl.testing import absltest

from research.tools import configure_cell


class PrinterDistanceWarningTest(absltest.TestCase):
  def test_the_default_layout_agrees_with_itself(self):
    self.assertIsNone(configure_cell.printer_distance_warning(0.5895, 0.5895))

  def test_a_rounding_is_tolerated(self):
    self.assertIsNone(configure_cell.printer_distance_warning(0.5895, 0.5950))
    self.assertIsNone(configure_cell.printer_distance_warning(0.598, 0.5895))

  def test_just_over_a_centimetre_warns(self):
    self.assertIsNotNone(
      configure_cell.printer_distance_warning(0.5895, 0.6001)
    )
    self.assertIsNotNone(
      configure_cell.printer_distance_warning(0.6001, 0.5895)
    )

  def test_the_door_test_layout_warns_with_the_shift(self):
    message = configure_cell.printer_distance_warning(0.80, 0.5895)
    self.assertIn("x 0.8000", message)
    self.assertIn("0.5895", message)
    self.assertIn("-0.2105", message)

  def test_the_cube40_layout_warns_with_the_shift(self):
    message = configure_cell.printer_distance_warning(-1.3, 0.5895)
    self.assertIn("+1.8895", message)

  def test_an_unreadable_pose_is_reported_not_ignored(self):
    self.assertIn(
      "could not read", configure_cell.printer_distance_warning(None, 0.6)
    )

  def test_the_tolerance_can_be_changed(self):
    self.assertIsNone(
      configure_cell.printer_distance_warning(0.5, 0.6, tolerance=0.2)
    )


def _solution(x):
  solution = mock.MagicMock()
  solution.world.get_transform.return_value.translation = [x, 0.0, 0.0]
  return solution


class LivePrinterTest(absltest.TestCase):
  def test_reads_the_printers_x_in_root(self):
    solution = _solution(0.8)
    self.assertEqual(configure_cell.live_printer_x(solution), 0.8)
    root, printer = solution.world.get_transform.call_args.args
    self.assertIs(root, solution.world.root)
    self.assertIs(printer, solution.world.printer)

  def test_an_error_gives_none(self):
    solution = mock.MagicMock()
    solution.world.get_transform.side_effect = RuntimeError("no such object")
    self.assertIsNone(configure_cell.live_printer_x(solution))


class CheckLivePrinterTest(absltest.TestCase):
  def test_a_match_says_nothing_and_goes_on(self):
    out = io.StringIO()
    self.assertTrue(
      configure_cell.check_live_printer(_solution(0.5895), 0.5895, False, out)
    )
    self.assertEqual(out.getvalue(), "")

  def test_a_mismatch_stops_unless_accepted(self):
    out = io.StringIO()
    self.assertFalse(
      configure_cell.check_live_printer(_solution(-1.3), 0.5895, False, out)
    )
    self.assertIn("WARNING", out.getvalue())
    self.assertIn("Nothing was changed", out.getvalue())
    out = io.StringIO()
    self.assertTrue(
      configure_cell.check_live_printer(_solution(-1.3), 0.5895, True, out)
    )
    self.assertIn("WARNING", out.getvalue())
    self.assertNotIn("Nothing was changed", out.getvalue())

  def test_an_unreadable_pose_warns_and_goes_on(self):
    solution = mock.MagicMock()
    solution.world.get_transform.side_effect = RuntimeError("x")
    out = io.StringIO()
    self.assertTrue(
      configure_cell.check_live_printer(solution, 0.5895, False, out)
    )
    self.assertIn("could not read", out.getvalue())


if __name__ == "__main__":
  absltest.main()
