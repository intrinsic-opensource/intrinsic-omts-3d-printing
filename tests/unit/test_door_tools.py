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

"""Tests for the door tools' safety checks (open_door_bt, control_door)."""

import contextlib
import io
import math
from unittest import mock

from absl.testing import absltest
from intrinsic.solutions import execution

from src.core import door
from src.core.config import load_app_config
from tools.printer import control_door, open_door_bt

_REBOT_CONFIG = "configs/rebot/app_config.yaml"


class _FakePrinter:
  joint_entity_names = ["door_hinge", "crank_pivot"]

  def __init__(self, angle_deg: float) -> None:
    self.joint_positions = [door.Q_UPPER - math.radians(angle_deg), 0.3]


def _solution(simulated: bool, belief_deg: float) -> mock.MagicMock:
  solution = mock.MagicMock()
  solution.is_simulated = simulated
  solution.world.get_kinematic_object.return_value = _FakePrinter(belief_deg)
  solution.world.list_object_names.return_value = ["printer"]
  return solution


def _quiet(fn, *args):
  out = io.StringIO()
  with contextlib.redirect_stdout(out):
    result = fn(*args)
  return result, out.getvalue()


class OpenDoorRefusalTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.door_cfg = load_app_config(_REBOT_CONFIG).door
    patcher = mock.patch.object(
      open_door_bt.sync_door, "gazebo_door_deg", return_value=0.3
    )
    self.gazebo = patcher.start()
    self.addCleanup(patcher.stop)

  def _refusal(self, solution, *argv):
    args = open_door_bt.parse_args(list(argv))
    return _quiet(open_door_bt.refusal, solution, self.door_cfg, args)

  def test_closed_simulated_door_runs(self):
    reason, out = self._refusal(_solution(True, 0.0))
    self.assertIsNone(reason)
    self.assertIn("Gazebo 0.3 deg", out)

  def test_open_gazebo_door_is_refused_even_when_the_operator_says_closed(self):
    self.gazebo.return_value = 30.0
    reason, _ = self._refusal(_solution(True, 0.0), "--door_is_closed")
    self.assertIn("Gazebo's door is 30.0 deg open", reason)

  def test_open_belief_door_is_refused(self):
    reason, _ = self._refusal(_solution(True, 135.0))
    self.assertIn("belief door is 135.0 deg open", reason)

  def test_unreadable_gazebo_needs_the_operators_word(self):
    self.gazebo.return_value = None
    reason, _ = self._refusal(_solution(True, 0.0))
    self.assertIn("Cannot read Gazebo", reason)
    reason, _ = self._refusal(_solution(True, 0.0), "--door_is_closed")
    self.assertIsNone(reason)

  def test_real_cell_needs_both_flags_and_never_reads_gazebo(self):
    for argv in ((), ("--allow_real",), ("--door_is_closed",)):
      with self.subTest(argv=argv):
        reason, _ = self._refusal(_solution(False, 0.0), *argv)
        self.assertIn("cannot be measured on a real printer", reason)
    reason, out = self._refusal(
      _solution(False, 0.0), "--allow_real", "--door_is_closed"
    )
    self.assertIsNone(reason)
    self.assertIn("cannot be measured", out)
    self.gazebo.assert_not_called()

  def test_closed_and_reach_tolerances_are_separate(self):
    # A wide reach tolerance must not widen what counts as closed.
    reason, _ = self._refusal(_solution(True, 3.0), "--reach_tol_deg=20")
    self.assertIn("belief door is 3.0 deg open", reason)
    self.gazebo.return_value = 3.0
    reason, _ = self._refusal(_solution(True, 0.0), "--reach_tol_deg=20")
    self.assertIn("Gazebo's door is 3.0 deg open", reason)
    reason, _ = self._refusal(_solution(True, 3.0), "--closed_tol_deg=4")
    self.assertIsNone(reason)

  def test_invalid_tolerances_exit_before_connecting(self):
    for argv in (
      "--closed_tol_deg=nan",
      "--closed_tol_deg=inf",
      "--closed_tol_deg=-1",
      "--closed_tol_deg=6",
      "--reach_tol_deg=nan",
      "--reach_tol_deg=-0.5",
      "--reach_tol_deg=21",
      "--tolerance_deg=100",
    ):
      with self.subTest(argv=argv):
        with mock.patch.object(open_door_bt.deployments, "connect") as connect:
          code, out = _quiet(open_door_bt.main, [argv])
        self.assertEqual(code, open_door_bt.EXIT_BAD_ARGS)
        self.assertIn("must be in", out)
        connect.assert_not_called()

  def test_tolerance_deg_is_an_alias_of_reach_tol_deg(self):
    args = open_door_bt.parse_args(["--tolerance_deg=7"])
    self.assertEqual(args.reach_tol_deg, 7.0)
    self.assertEqual(args.closed_tol_deg, 2.0)

  def test_main_refuses_before_running_the_tree(self):
    solution = _solution(True, 90.0)
    with (
      mock.patch.object(
        open_door_bt.deployments, "connect", return_value=solution
      ),
      mock.patch.object(open_door_bt, "build_tree"),
    ):
      code, out = _quiet(open_door_bt.main, [])
    self.assertEqual(code, open_door_bt.EXIT_REFUSED)
    self.assertIn("Not running", out)
    solution.executive.run.assert_not_called()


class OpenDoorReportTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.door_cfg = load_app_config(_REBOT_CONFIG).door  # target 135
    patcher = mock.patch.object(
      open_door_bt.sync_door, "gazebo_door_deg", return_value=133.0
    )
    self.gazebo = patcher.start()
    self.addCleanup(patcher.stop)

  def _report(self, solution, ok=True):
    return _quiet(open_door_bt.report, solution, self.door_cfg, ok, 2.0)

  def test_target_reached_within_the_tolerance(self):
    code, out = self._report(_solution(True, 133.5))
    self.assertEqual(code, 0)
    self.assertIn("Belief door angle: 133.5 deg (target 135)", out)
    self.assertIn("Gazebo door angle (simulation oracle): 133.0 deg", out)
    self.assertIn("Result from Gazebo (measured)", out)
    self.assertNotIn("Belief not updated", out)

  def test_a_fallback_arc_exits_below_target(self):
    self.gazebo.return_value = 114.0
    code, out = self._report(_solution(True, 114.0))
    self.assertEqual(code, open_door_bt.EXIT_BELOW_TARGET)
    self.assertIn("below the target", out)

  def test_simulation_exits_on_gazebo_not_on_the_belief(self):
    # The tree's belief write failed: the belief stays closed, the door
    # opened.
    self.gazebo.return_value = 134.0
    code, out = self._report(_solution(True, 0.0))
    self.assertEqual(code, 0)
    self.assertIn("Belief not updated", out)
    self.assertNotIn("below the target", out)
    # The belief says the planned angle, the door stopped short.
    self.gazebo.return_value = 100.0
    code, out = self._report(_solution(True, 135.0))
    self.assertEqual(code, open_door_bt.EXIT_BELOW_TARGET)
    self.assertIn("Belief not updated", out)
    self.assertIn("stopped at 100.0 deg", out)

  def test_unreadable_gazebo_falls_back_to_the_belief(self):
    self.gazebo.return_value = None
    code, out = self._report(_solution(True, 114.0))
    self.assertEqual(code, open_door_bt.EXIT_BELOW_TARGET)
    self.assertIn("Result from the belief (Gazebo unreadable)", out)

  def test_a_failed_tree_exits_tree_failed(self):
    code, _ = self._report(_solution(True, 0.0), ok=False)
    self.assertEqual(code, open_door_bt.EXIT_TREE_FAILED)

  def test_a_real_cell_reports_without_the_oracle(self):
    code, out = self._report(_solution(False, 135.0))
    self.assertEqual(code, 0)
    self.assertNotIn("Gazebo", out)
    self.assertIn("commanded", out)
    self.gazebo.assert_not_called()


class OpenDoorMainTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    for patcher in (
      mock.patch.object(
        open_door_bt.sync_door, "gazebo_door_deg", return_value=0.0
      ),
      mock.patch.object(open_door_bt, "build_tree"),
    ):
      patcher.start()
      self.addCleanup(patcher.stop)

  def _main(self, solution, *argv):
    with mock.patch.object(
      open_door_bt.deployments, "connect", return_value=solution
    ):
      return _quiet(open_door_bt.main, list(argv))

  def test_a_failed_tree_exits_1(self):
    solution = _solution(True, 0.0)
    solution.executive.run.side_effect = execution.ExecutionFailedError("x")
    code, out = self._main(solution)
    self.assertEqual(code, open_door_bt.EXIT_TREE_FAILED)
    self.assertIn("The tree failed", out)

  def test_real_cell_writes_the_belief_door_closed_before_the_run(self):
    # The last real run's update_world left the belief door at 135 deg.
    solution = _solution(False, 135.0)
    calls = []
    solution.world.update_joint_positions.side_effect = (
      lambda printer, positions: calls.append(("write", list(positions)))
    )
    solution.executive.run.side_effect = lambda tree: calls.append(("run",))
    code, out = self._main(solution, "--allow_real", "--door_is_closed")
    self.assertEqual(code, 0)
    self.assertEqual(calls[0], ("write", [door.Q_UPPER, 0.3]))
    self.assertEqual(calls[1], ("run",))
    self.assertIn("Wrote the belief door joint closed", out)

  def test_real_cell_without_both_flags_writes_nothing(self):
    solution = _solution(False, 135.0)
    code, _ = self._main(solution, "--door_is_closed")
    self.assertEqual(code, open_door_bt.EXIT_REFUSED)
    solution.world.update_joint_positions.assert_not_called()
    solution.executive.run.assert_not_called()

  def test_a_simulated_cell_never_writes_the_belief_door(self):
    solution = _solution(True, 0.0)
    self._main(solution, "--door_is_closed")
    solution.executive.run.assert_called_once()
    solution.world.update_joint_positions.assert_not_called()

  def test_setup_errors_have_their_own_exit_code(self):
    no_joint = _solution(True, 0.0)
    no_joint.world.get_kinematic_object.return_value.joint_entity_names = [
      "crank_pivot"
    ]
    for case, solution, argv in (
      ("connect fails", ConnectionError("x"), []),
      ("no door section", no_joint, ["--config=configs/omts/app_config.yaml"]),
      ("no door joint", no_joint, []),
    ):
      with self.subTest(case=case):
        kw = (
          {"side_effect": solution}
          if isinstance(solution, Exception)
          else {"return_value": solution}
        )
        with mock.patch.object(open_door_bt.deployments, "connect", **kw):
          code, out = _quiet(open_door_bt.main, argv)
        self.assertEqual(code, open_door_bt.EXIT_SETUP_FAILED)
        self.assertIn("Setup failed, nothing ran", out)
    no_joint.executive.run.assert_not_called()


class ControlDoorTest(absltest.TestCase):
  def _target(self, *argv):
    return control_door.target_angle(control_door.parse_args(list(argv)))

  def test_default_action_only_reads(self):
    self.assertEqual(control_door.parse_args([]).action, "status")
    self.assertIsNone(self._target())

  def test_valid_targets(self):
    self.assertEqual(self._target("--action=open"), door.Q_LOWER)
    self.assertEqual(self._target("--action=close"), door.Q_UPPER)
    self.assertAlmostEqual(
      self._target("--action=set", "--theta_deg=90"), math.pi / 2
    )
    self.assertEqual(self._target("--action=set", "--angle=1.0"), 1.0)

  def test_set_needs_exactly_one_angle(self):
    for argv in (
      ("--action=set",),
      ("--action=set", "--angle=1.0", "--theta_deg=90"),
    ):
      with self.subTest(argv=argv):
        with self.assertRaisesRegex(ValueError, "exactly one"):
          self._target(*argv)
    with mock.patch.object(control_door.deployments, "connect") as connect:
      code, _ = _quiet(control_door.main, ["--action=set"])
    self.assertEqual(code, 2)
    connect.assert_not_called()

  def test_nan_and_out_of_range_angles_are_rejected(self):
    for argv in (
      ("--action=set", "--angle=nan"),
      ("--action=set", "--angle=7.5"),
      ("--action=set", "--angle=-0.1"),
      ("--action=set", "--theta_deg=nan"),
      ("--action=set", "--theta_deg=200"),
    ):
      with self.subTest(argv=argv):
        with self.assertRaises(ValueError):
          self._target(*argv)

  def test_writes_are_refused_on_a_real_cell(self):
    solution = _solution(False, 0.0)
    with mock.patch.object(
      control_door.deployments, "connect", return_value=solution
    ):
      code, out = _quiet(control_door.main, ["--action=open"])
      self.assertEqual(code, 1)
      self.assertIn("refusing", out)
      solution.world.update_joint_positions.assert_not_called()
      code, out = _quiet(control_door.main, [])
    self.assertEqual(code, 0)
    self.assertIn("Belief door angle: 0.0 deg", out)

  def test_an_invalid_angle_exits_before_connecting(self):
    with mock.patch.object(control_door.deployments, "connect") as connect:
      code, _ = _quiet(control_door.main, ["--action=set", "--angle=nan"])
    self.assertEqual(code, 2)
    connect.assert_not_called()

  def test_a_simulated_write_sets_only_the_door_joint(self):
    solution = _solution(True, 0.0)
    with (
      mock.patch.object(
        control_door.deployments, "connect", return_value=solution
      ),
      mock.patch.object(control_door, "check_frames"),
    ):
      code, _ = _quiet(
        control_door.main, ["--action=set", "--angle=1.0", "--no-reset_sim"]
      )
    self.assertEqual(code, 0)
    _, positions = solution.world.update_joint_positions.call_args.args
    self.assertEqual(positions, [1.0, 0.3])
    solution.simulator.reset.assert_not_called()


if __name__ == "__main__":
  absltest.main()
