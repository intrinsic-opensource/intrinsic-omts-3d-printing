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

"""The print phase of `omts_app --wait_for_print` (step 5g, research/HANDOFF.md).

Before the pick cycle: while the printer prints, wait for the printer service's
model of the job and register the pose estimator of the preloaded target the
job's file names; then wait for the finished, cooled bed. That is one tree
(`src/behaviors/prepare_printed_part.py`, then `wait_printed_part_ready.py`) run
on the executive. The file name is known only after it, so the pick cycle's
config is rebuilt with that target's ids (`printed_targets.config_for_target`)
and the cycle tree is built after.

In simulation only, the part is then put on the bed: no tree node can make a
part appear in Gazebo (`update_world` changes the belief world, and the
simulation changes only on a reset), so this stands in for the finished print.
In a real cell the part is already on the bed and nothing is placed.
"""

import logging

import grpc
from intrinsic.math.python import data_types
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import cel, deployments

from src.behaviors.prepare_printed_part import (
  build_prepare_printed_part_subtree,
)
from src.behaviors.wait_printed_part_ready import (
  build_wait_printed_part_ready_subtree,
)
from src.core import printed_targets
from src.core.config import AppConfig, PrinterConfig
from src.utils.world_utils import find_file


def build_print_phase_tree(
  solution: deployments.Solution,
  config: AppConfig,
  targets: dict,
  after_job_id: int | None = None,
) -> tuple[bt.BehaviorTree, object]:
  """The print phase's tree, and its model wait's action (whose result holds
  the job's id and file name)."""
  printer = config.printer
  prepare, model_wait = build_prepare_printed_part_subtree(
    solution,
    targets,
    printer_name=printer.printer_service_name,
    train_service_name=printer.train_service_name,
    after_job_id=after_job_id,
    timeout_seconds=printer.wait_timeout_seconds,
  )
  ready, _, _ = build_wait_printed_part_ready_subtree(
    solution,
    printer_name=printer.printer_service_name,
    job_id=cel.CelExpression(model_wait.result.model.job_id),
    timeout_seconds=printer.wait_timeout_seconds,
  )
  tree = bt.BehaviorTree(
    name="Print phase", root=bt.Sequence(children=[prepare, ready])
  )
  return tree, model_wait


def _find_object(world, name: str):
  """The world object called `name`, or None."""
  try:
    return world.get_object(name)
  except grpc.RpcError as exc:
    if exc.code() == grpc.StatusCode.NOT_FOUND:
      return None
    raise


def put_part_on_bed(
  solution: deployments.Solution,
  config: PrinterConfig,
  targets: dict,
  target: printed_targets.PrintedTarget,
) -> None:
  """Simulation only: the target on the bed, the others parked, and the
  simulator reset so that Gazebo shows it (belief world and simulation)."""
  world = solution.world
  part = _find_object(world, target.name)
  if part is None:
    raise RuntimeError(
      f"{target.name} is not in the world: deploy with --//:test_parts, or "
      "import it"
    )
  printer = _find_object(world, config.printer_object_name)
  if printer is None:
    raise RuntimeError(f"{config.printer_object_name} is not in the world")
  world_t_printer = world.get_transform(
    node_a=world.root, node_b=printer
  ).matrix4x4()

  def place(obj, pose: printed_targets.Pose) -> None:
    (x, y, z), (qx, qy, qz, qw) = pose
    world.update_transform(
      node_a=world.root,
      node_b=obj,
      a_t_b=data_types.Pose3(
        data_types.Rotation3(data_types.Quaternion([qx, qy, qz, qw])),
        [x, y, z],
      ),
    )

  place(part, printed_targets.bed_pose(world_t_printer, config, target))
  others = [name for name in targets if name != target.name]
  for index, name in enumerate(others):
    other = _find_object(world, name)
    if other is None:
      continue  # Not deployed (--//:test_parts): nothing to park.
    other_target = printed_targets.target_for_file(targets, name)
    place(other, printed_targets.parking_pose(index, other_target, config))
  solution.simulator.reset()
  logging.info("Put %s on the bed and reset the simulation", target.name)


def run_print_phase(
  solution: deployments.Solution,
  config: AppConfig,
  after_job_id: int | None = None,
) -> AppConfig:
  """Runs the print phase and returns the cell config for the printed part.

  Args:
      solution: Connected deployment, with the printer, train service and
        registration skills.
      config: Cell configuration with a `printer` section.
      after_job_id: Ignore jobs up to this id: wait for a newer one.

  Returns:
      `config` with the pose estimator, scene object and workpiece of the
      target the printed file names.
  """
  if config.printer is None:
    raise ValueError(
      "--wait_for_print needs a 'printer' section in the cell config"
    )
  targets = printed_targets.load_targets(find_file(config.printer.targets_file))
  tree, model_wait = build_print_phase_tree(
    solution, config, targets, after_job_id
  )
  logging.info("Waiting for the printer's job model and the cooled bed...")
  executive = solution.executive
  executive.run(tree)
  job = executive.operation.blackboard.get_value(model_wait.result)
  target = printed_targets.target_for_file(targets, job.model.file_name)
  logging.info(
    "Job %d prints %s: target %s",
    job.model.job_id,
    job.model.file_name,
    target.name,
  )
  if solution.is_simulated and solution.simulator is not None:
    put_part_on_bed(solution, config.printer, targets, target)
  return printed_targets.config_for_target(config, target)
