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
elsewhere, and the guard that refuses a cell in another layout
(configure_cell --apply, fill_outfeed)."""

import io
from unittest import mock

from absl.testing import absltest
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import deployments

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


def _solution(x, parent="root"):
  solution = mock.MagicMock()
  solution.is_simulated = True
  solution.world.get_transform.return_value.translation = [x, 0.0, 0.0]
  if parent is None:
    type(solution.world.printer).parent = mock.PropertyMock(
      side_effect=RuntimeError("no parent")
    )
  else:
    solution.world.printer.parent.name = parent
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

  def test_reads_the_printers_parent(self):
    self.assertEqual(
      configure_cell.live_printer_parent(_solution(0.8, "rebot_ground")),
      "rebot_ground",
    )
    self.assertIsNone(configure_cell.live_printer_parent(_solution(0.8, None)))


class CheckLivePrinterTest(absltest.TestCase):
  def _check(self, solution, distance, accept=False, explicit=False):
    out = io.StringIO()
    go_on = configure_cell.check_live_printer(
      solution, distance, accept, out, explicit=explicit
    )
    return go_on, out.getvalue()

  def test_a_match_says_nothing_and_goes_on(self):
    go_on, text = self._check(_solution(0.5895), 0.5895)
    self.assertTrue(go_on)
    self.assertEqual(text, "")

  def test_moving_the_default_layouts_printer_only_warns(self):
    # The documented example: --printer_distance 0.62 on the default cell.
    for explicit in (True, False):
      go_on, text = self._check(_solution(0.5895), 0.62, explicit=explicit)
      self.assertTrue(go_on)
      self.assertIn("WARNING", text)
      self.assertNotIn("Nothing was changed", text)

  def test_a_layout_stops_unless_accepted(self):
    for explicit in (True, False):
      go_on, text = self._check(
        _solution(-1.3, "rebot_ground"), 0.5895, explicit=explicit
      )
      self.assertFalse(go_on)
      self.assertIn("rebot_ground", text)
      self.assertIn("Nothing was changed", text)
    go_on, text = self._check(_solution(-1.3, "rebot_ground"), 0.5895, True)
    self.assertTrue(go_on)
    self.assertIn("WARNING", text)
    self.assertNotIn("Nothing was changed", text)

  def test_an_unreadable_parent_stops_only_an_implicit_distance(self):
    go_on, text = self._check(_solution(0.8, None), 0.5895)
    self.assertFalse(go_on)
    self.assertIn("parent could not be read", text)
    go_on, _ = self._check(_solution(0.8, None), 0.5895, explicit=True)
    self.assertTrue(go_on)

  def test_an_unreadable_pose_warns_and_goes_on(self):
    solution = mock.MagicMock()
    solution.world.get_transform.side_effect = RuntimeError("x")
    go_on, text = self._check(solution, 0.5895)
    self.assertTrue(go_on)
    self.assertIn("could not read", text)


def _apply(solution, accept=False, explicit=False):
  """Runs configure_cell._apply against `solution` with the default cell's
  values."""
  with (
    mock.patch.object(deployments, "connect", return_value=solution),
    # The tree nodes check their action; the solution here is a mock.
    mock.patch.object(bt, "Task"),
    mock.patch.object(bt, "BehaviorTree"),
    mock.patch.object(bt, "Sequence"),
    mock.patch("sys.stderr", new_callable=io.StringIO),
    mock.patch("sys.stdout", new_callable=io.StringIO),
  ):
    configure_cell._apply(
      "localhost:17080",
      0.5895,
      (0.0, 0.0, 0.0),
      75.0,
      "test_cuboid_40x40x40",
      0.02,
      False,
      [],
      _OUTFEED,
      accept_printer_move=accept,
      explicit_distance=explicit,
    )


_OUTFEED = {
  "layout": "line",
  "count": 2,
  "line": {"y": -0.2, "start_x": 0.3, "spacing": 0.1},
}


class ApplyGuardTest(absltest.TestCase):
  """The guard as `_apply` (configure_cell --apply) calls it."""

  def test_a_layout_is_refused_before_the_skill_runs(self):
    solution = _solution(-1.3, "rebot_ground")
    with self.assertRaises(SystemExit) as raised:
      _apply(solution)
    self.assertEqual(raised.exception.code, 2)
    solution.skills.ai.omts.configure_cell.assert_not_called()
    solution.executive.run.assert_not_called()

  def test_accept_printer_move_applies_a_layout(self):
    solution = _solution(-1.3, "rebot_ground")
    _apply(solution, accept=True)
    solution.skills.ai.omts.configure_cell.assert_called_once()
    self.assertEqual(
      solution.skills.ai.omts.configure_cell.call_args.kwargs[
        "printer_distance_m"
      ],
      0.5895,
    )
    self.assertEqual(solution.executive.run.call_count, 2)

  def test_the_default_layout_is_applied_with_an_explicit_distance(self):
    solution = _solution(0.62)
    _apply(solution, explicit=True)
    solution.skills.ai.omts.configure_cell.assert_called_once()


class MainPassesTheFlagsTest(absltest.TestCase):
  def _main(self, argv):
    with (
      mock.patch.object(configure_cell, "_apply") as apply,
      mock.patch("sys.stdout", new_callable=io.StringIO),
    ):
      configure_cell.main(
        ["--out", self.create_tempdir().full_path, "--apply", "--skip_checks"]
        + argv
      )
    return apply.call_args.kwargs

  def test_an_explicit_distance_is_marked_explicit(self):
    kwargs = self._main(["--printer_distance", "0.62"])
    self.assertTrue(kwargs["explicit_distance"])
    self.assertFalse(kwargs["accept_printer_move"])

  def test_the_config_distance_is_not_explicit(self):
    kwargs = self._main([])
    self.assertFalse(kwargs["explicit_distance"])

  def test_accept_printer_move_and_force_reach_apply(self):
    self.assertTrue(
      self._main(["--accept_printer_move"])["accept_printer_move"]
    )
    self.assertTrue(self._main(["--force"])["accept_printer_move"])


if __name__ == "__main__":
  absltest.main()
