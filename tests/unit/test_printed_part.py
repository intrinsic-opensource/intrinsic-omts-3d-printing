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

import grpc
from absl.testing import absltest

from src import main as omts_main
from src import printed_part
from src.core import printed_targets
from src.core.config import load_app_config

_TARGETS = {
  "rebot_printed_part": {
    "size_m": [0.04, 0.04, 0.03],
    "pose_estimator_id": "ai.intrinsic.rebot_printed_part_on_table_025",
    "confidence_threshold": 0.25,
  },
  "test_benchy": {
    "size_m": [0.0595, 0.031, 0.048],
    "pose_estimator_id": "ai.intrinsic.test_benchy_object_on_a_table",
    "confidence_threshold": 0.25,
  },
  "test_cuboid": {
    "size_m": [0.04, 0.04, 0.02],
    "pose_estimator_id": "ai.intrinsic.test_cuboid",
    "confidence_threshold": 0.25,
  },
}
_IDENTITY = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


class _NotFound(grpc.RpcError):
  def code(self):
    return grpc.StatusCode.NOT_FOUND


class _World:
  def __init__(self, names):
    self.root = "root"
    self.objects = {name: mock.Mock(name=name) for name in names}
    self.updates = []

  def get_object(self, name):
    if name not in self.objects:
      raise _NotFound()
    return self.objects[name]

  def get_transform(self, node_a, node_b):
    return mock.Mock(matrix4x4=lambda: _IDENTITY)

  def update_transform(self, node_a, node_b, a_t_b):
    name = next(n for n, o in self.objects.items() if o is node_b)
    self.updates.append((name, tuple(round(v, 4) for v in a_t_b.translation)))


def _solution(names):
  solution = mock.Mock()
  solution.world = _World(names)
  return solution


class PutPartOnBedTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.config = load_app_config("configs/rebot/app_config.yaml")
    self.target = printed_targets.target_for_file(
      _TARGETS, "test_benchy.bgcode"
    )

  def test_the_target_goes_on_the_bed_and_the_others_are_parked(self):
    solution = _solution(["printer", *_TARGETS])
    printed_part.put_part_on_bed(
      solution, self.config.printer, _TARGETS, self.target
    )
    updates = dict(solution.world.updates)
    self.assertEqual(updates["test_benchy"], (0.0064, 0.0295, 0.1434 + 0.024))
    self.assertEqual(updates["rebot_printed_part"], (-0.85, -0.75, 0.015))
    self.assertEqual(updates["test_cuboid"], (-0.85, -0.5, 0.01))
    solution.simulator.reset.assert_called_once_with()

  def test_parts_that_are_not_deployed_are_skipped(self):
    solution = _solution(["printer", "test_benchy"])
    printed_part.put_part_on_bed(
      solution, self.config.printer, _TARGETS, self.target
    )
    self.assertEqual([n for n, _ in solution.world.updates], ["test_benchy"])
    solution.simulator.reset.assert_called_once_with()

  def test_a_target_that_is_not_in_the_world_fails_without_a_reset(self):
    solution = _solution(["printer", "rebot_printed_part"])
    with self.assertRaisesRegex(
      RuntimeError, "test_benchy is not in the world"
    ):
      printed_part.put_part_on_bed(
        solution, self.config.printer, _TARGETS, self.target
      )
    self.assertEmpty(solution.world.updates)
    solution.simulator.reset.assert_not_called()

  def test_a_missing_printer_fails(self):
    solution = _solution(["test_benchy"])
    with self.assertRaisesRegex(RuntimeError, "printer is not in the world"):
      printed_part.put_part_on_bed(
        solution, self.config.printer, _TARGETS, self.target
      )


class RunPrintPhaseTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.config = load_app_config("configs/rebot/app_config.yaml")
    self.solution = _solution(["printer", *_TARGETS])
    self.solution.is_simulated = True
    job = self.solution.executive.operation.blackboard.get_value.return_value
    job.model.job_id = 7
    job.model.file_name = "test_benchy.bgcode"
    patcher = mock.patch.object(
      printed_part,
      "build_print_phase_tree",
      return_value=(mock.Mock(name="tree"), mock.Mock(name="model_wait")),
    )
    self.build = patcher.start()
    self.addCleanup(patcher.stop)
    patcher = mock.patch.object(
      printed_part.printed_targets, "load_targets", return_value=_TARGETS
    )
    patcher.start()
    self.addCleanup(patcher.stop)

  def test_returns_the_config_of_the_printed_part_and_places_it_in_sim(self):
    new = printed_part.run_print_phase(self.solution, self.config, 3)
    self.assertEqual(self.build.call_args.args[3], 3)
    self.solution.executive.run.assert_called_once_with(
      self.build.return_value[0]
    )
    self.assertEqual(new.cycle.workpiece_id, "test_benchy")
    self.assertEqual(new.vision.scene_object_id, "ai.intrinsic.test_benchy")
    self.assertIn("test_benchy", dict(self.solution.world.updates))
    self.solution.simulator.reset.assert_called_once_with()

  def test_a_real_cell_places_nothing(self):
    self.solution.is_simulated = False
    new = printed_part.run_print_phase(self.solution, self.config)
    self.assertEqual(new.cycle.workpiece_id, "test_benchy")
    self.assertEmpty(self.solution.world.updates)
    self.solution.simulator.reset.assert_not_called()

  def test_an_unknown_file_fails_before_any_placement(self):
    job = self.solution.executive.operation.blackboard.get_value.return_value
    job.model.file_name = "mystery.bgcode"
    with self.assertRaises(printed_targets.UnknownPrintedFileError):
      printed_part.run_print_phase(self.solution, self.config)
    self.assertEmpty(self.solution.world.updates)
    self.solution.simulator.reset.assert_not_called()

  def test_needs_a_printer_section(self):
    omts = load_app_config("configs/omts/app_config.yaml")
    with self.assertRaisesRegex(ValueError, "'printer' section"):
      printed_part.run_print_phase(self.solution, omts)
    self.solution.executive.run.assert_not_called()


class MainWiringTest(absltest.TestCase):
  @mock.patch.object(omts_main, "build_machine_tending_behavior_tree")
  @mock.patch.object(omts_main.deployments, "connect")
  def test_the_cycle_is_built_for_the_printed_part(self, connect, build):
    solution = connect.return_value
    solution.resources = {
      "orbbec_camera": mock.Mock(),
      "nvidia_pose_estimator_service": mock.Mock(),
    }
    config = load_app_config("configs/rebot/app_config.yaml")
    new = printed_targets.config_for_target(
      config, printed_targets.target_for_file(_TARGETS, "test_benchy.gcode")
    )
    with mock.patch.object(
      omts_main.printed_part, "run_print_phase", return_value=new
    ) as phase:
      omts_main.run_machine_tending_pipeline(
        solution_address="localhost:17080",
        config=config,
        wait_for_print=True,
        after_job_id=4,
      )
    phase.assert_called_once_with(solution, config, 4)
    self.assertEqual(
      build.call_args.kwargs["config"].cycle.workpiece_id, "test_benchy"
    )

  @mock.patch.object(omts_main, "build_machine_tending_behavior_tree")
  @mock.patch.object(omts_main.deployments, "connect")
  def test_without_the_flag_the_print_phase_does_not_run(self, connect, build):
    connect.return_value.resources = {
      "orbbec_camera": mock.Mock(),
      "nvidia_pose_estimator_service": mock.Mock(),
    }
    config = load_app_config("configs/rebot/app_config.yaml")
    with mock.patch.object(omts_main.printed_part, "run_print_phase") as phase:
      omts_main.run_machine_tending_pipeline(
        solution_address="localhost:17080", config=config
      )
    phase.assert_not_called()
    self.assertEqual(
      build.call_args.kwargs["config"].cycle.workpiece_id, "rebot_printed_part"
    )


if __name__ == "__main__":
  absltest.main()
