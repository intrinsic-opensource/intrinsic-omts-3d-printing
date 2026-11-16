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
job's file names; wait for the finished, cooled bed; clear the bed and create the
part there from its installed asset. That is one tree
(`src/behaviors/prepare_printed_part.py`, `wait_printed_part_ready.py`, then
`create_printed_part.py`) run on the executive. The choice of target lives in
the tree: the host reads only the job's id and never the file name, so it holds
no mapping and rebuilds no config for the part.

The cycle is a second operation, which cannot see the first one's blackboard, so
it starts with a short subtree that takes the registered estimator again from the
same job (`build_ensure_estimator_subtree`; a no-op registration). The cycle
config names one world object and takes its pose estimator from the blackboard
(`printed_targets.config_for_printed_part`).

Between the two operations, in simulation only, the simulator is reset: the
part is created in the belief world, and Gazebo changes only by a reset, which no
tree node can make. In a real cell the part is already on the bed and nothing is
reset.
"""

import dataclasses
import logging

from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import cel, deployments

from src.behaviors.create_printed_part import build_create_printed_part_subtree
from src.behaviors.prepare_printed_part import (
  build_ensure_estimator_subtree,
  build_prepare_printed_part_subtree,
)
from src.behaviors.wait_printed_part_ready import (
  build_wait_printed_part_ready_subtree,
)
from src.core import printed_targets
from src.core.config import AppConfig
from src.utils.world_utils import find_file


@dataclasses.dataclass(frozen=True)
class PrintPhase:
  """What the cycle needs from the print phase.

  Attributes:
      config: The cell config for the printed part.
      prelude: A node to run first in the cycle's operation: it leaves the
        printed part's pose estimator on the blackboard.
  """

  config: AppConfig
  prelude: bt.Node


def build_print_phase_tree(
  solution: deployments.Solution,
  config: AppConfig,
  targets: dict,
  after_job_id: int | None = None,
) -> tuple[bt.BehaviorTree, object]:
  """The print phase's tree, and its model wait's action (whose result holds
  the job's id)."""
  printer = config.printer
  prepare, model_wait = build_prepare_printed_part_subtree(
    solution,
    targets,
    printer_name=printer.printer_service_name,
    train_service_name=printer.train_service_name,
    estimator_key=printer.estimator_key,
    after_job_id=after_job_id,
    timeout_seconds=printer.wait_timeout_seconds,
  )
  ready, _, _ = build_wait_printed_part_ready_subtree(
    solution,
    printer_name=printer.printer_service_name,
    job_id=cel.CelExpression(model_wait.result.model.job_id),
    timeout_seconds=printer.wait_timeout_seconds,
  )
  create = build_create_printed_part_subtree(
    solution, targets, f"{model_wait.result.model.file_name}", printer
  )
  tree = bt.BehaviorTree(
    name="Print phase", root=bt.Sequence(children=[prepare, ready, create])
  )
  return tree, model_wait


def run_print_phase(
  solution: deployments.Solution,
  config: AppConfig,
  after_job_id: int | None = None,
) -> PrintPhase:
  """Runs the print phase and returns what the pick cycle needs.

  Args:
      solution: Connected deployment, with the printer, train service,
        registration and `create_object` skills.
      config: Cell configuration with a `printer` section.
      after_job_id: Ignore jobs up to this id: wait for a newer one.
  """
  if config.printer is None:
    raise ValueError(
      "--wait_for_print needs a 'printer' section in the cell config"
    )
  printer = config.printer
  targets = printed_targets.load_targets(find_file(printer.targets_file))
  tree, model_wait = build_print_phase_tree(
    solution, config, targets, after_job_id
  )
  logging.info("Waiting for the printer's job model and the cooled bed...")
  executive = solution.executive
  executive.run(tree)
  job_id = executive.operation.blackboard.get_value(
    model_wait.result
  ).model.job_id
  logging.info("Job %d printed; the part is in the world", job_id)
  if solution.is_simulated and solution.simulator is not None:
    solution.simulator.reset()
    logging.info("Reset the simulation, which now has the part on the bed")
  prelude = build_ensure_estimator_subtree(
    solution,
    targets,
    job_id,
    printer_name=printer.printer_service_name,
    train_service_name=printer.train_service_name,
    estimator_key=printer.estimator_key,
  )
  return PrintPhase(printed_targets.config_for_printed_part(config), prelude)
