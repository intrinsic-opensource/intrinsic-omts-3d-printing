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

"""Unit tests for the print phase of omts_app (src/printed_part.py)."""

from unittest import mock

from absl.testing import absltest

from src import main as omts_main
from src import printed_part
from src.core.config import load_app_config


class RunPrintPhaseTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.config = load_app_config("configs/rebot/app_config.yaml")
    self.solution = mock.Mock()
    self.solution.is_simulated = True
    job = self.solution.executive.operation.blackboard.get_value.return_value
    job.model.job_id = 7
    self.patches = {}
    for name, value in (
      ("build_print_phase_tree", (mock.Mock(name="tree"), mock.Mock())),
      ("build_ensure_estimator_subtree", mock.Mock(name="prelude")),
    ):
      patcher = mock.patch.object(printed_part, name, return_value=value)
      self.patches[name] = patcher.start()
      self.addCleanup(patcher.stop)
    patcher = mock.patch.object(
      printed_part.printed_targets, "load_targets", return_value={"t": {}}
    )
    patcher.start()
    self.addCleanup(patcher.stop)

  def test_runs_the_tree_and_returns_the_config_and_the_prelude(self):
    phase = printed_part.run_print_phase(self.solution, self.config, 3)
    build = self.patches["build_print_phase_tree"]
    self.assertEqual(build.call_args.args[3], 3)
    self.solution.executive.run.assert_called_once_with(build.return_value[0])
    self.assertEqual(phase.config.cycle.workpiece_id, "printed_part")
    self.assertEqual(
      phase.config.vision.pose_estimator_key, "printed_estimator"
    )
    ensure = self.patches["build_ensure_estimator_subtree"]
    self.assertEqual(ensure.call_args.args[2], 7)  # the job's id, nothing else
    self.assertIs(phase.prelude, ensure.return_value)

  def test_the_simulator_is_reset_after_the_tree_in_simulation(self):
    order = []
    self.solution.executive.run.side_effect = lambda *_: order.append("run")
    self.solution.simulator.reset.side_effect = lambda: order.append("reset")
    printed_part.run_print_phase(self.solution, self.config)
    self.assertEqual(order, ["run", "reset"])

  def test_a_real_cell_resets_nothing(self):
    self.solution.is_simulated = False
    printed_part.run_print_phase(self.solution, self.config)
    self.solution.simulator.reset.assert_not_called()

  def test_a_failed_tree_stops_before_any_reset(self):
    self.solution.executive.run.side_effect = RuntimeError("not ready")
    with self.assertRaises(RuntimeError):
      printed_part.run_print_phase(self.solution, self.config)
    self.solution.simulator.reset.assert_not_called()

  def test_needs_a_printer_section(self):
    omts = load_app_config("configs/omts/app_config.yaml")
    with self.assertRaisesRegex(ValueError, "'printer' section"):
      printed_part.run_print_phase(self.solution, omts)
    self.solution.executive.run.assert_not_called()


class MainWiringTest(absltest.TestCase):
  def _solution(self, connect):
    connect.return_value.resources = {
      "orbbec_camera": mock.Mock(),
      "nvidia_pose_estimator_service": mock.Mock(),
    }

  @mock.patch.object(omts_main, "build_machine_tending_behavior_tree")
  @mock.patch.object(omts_main.deployments, "connect")
  def test_the_cycle_is_built_for_the_printed_part(self, connect, build):
    self._solution(connect)
    config = load_app_config("configs/rebot/app_config.yaml")
    phase = printed_part.PrintPhase(
      config=printed_part.printed_targets.config_for_printed_part(config),
      prelude=mock.Mock(name="prelude"),
    )
    with mock.patch.object(
      omts_main.printed_part, "run_print_phase", return_value=phase
    ) as run:
      omts_main.run_machine_tending_pipeline(
        solution_address="localhost:17080",
        config=config,
        wait_for_print=True,
        after_job_id=4,
      )
    run.assert_called_once_with(connect.return_value, config, 4)
    kwargs = build.call_args.kwargs
    self.assertEqual(kwargs["config"].cycle.workpiece_id, "printed_part")
    self.assertIs(kwargs["prelude"], phase.prelude)

  @mock.patch.object(omts_main, "build_machine_tending_behavior_tree")
  @mock.patch.object(omts_main.deployments, "connect")
  def test_without_the_flag_the_print_phase_does_not_run(self, connect, build):
    self._solution(connect)
    config = load_app_config("configs/rebot/app_config.yaml")
    with mock.patch.object(omts_main.printed_part, "run_print_phase") as run:
      omts_main.run_machine_tending_pipeline(
        solution_address="localhost:17080", config=config
      )
    run.assert_not_called()
    kwargs = build.call_args.kwargs
    self.assertEqual(kwargs["config"].cycle.workpiece_id, "rebot_printed_part")
    self.assertIsNone(kwargs["prelude"])


if __name__ == "__main__":
  absltest.main()
