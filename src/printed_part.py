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

The cycle is a second operation. It is started with `keep_blackboard=True`, so it
reads the pose estimator that the first operation left on the blackboard; the
cycle config names one world object and takes its estimator from there
(`printed_targets.config_for_printed_part`). A second operation does not see the
first one's blackboard unless it is started with that option.

Why two operations: in simulation, the part exists only in the belief world after
the first one, and the platform syncs the simulation to the belief world as an
option on starting an operation, `start_from_world_state=BELIEF`; no tree node
can do it, and `Simulation.reset()` is deprecated in favour of it. So the cycle
starts there. In a real cell the part is already on the bed, and the same call is
made without that option.
"""

import dataclasses
import logging
from typing import Any

from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import cel, deployments, worlds

from src.behaviors.create_printed_part import build_create_printed_part_subtree
from src.behaviors.prepare_printed_part import (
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
      run_options: Keyword arguments for `executive.run` of the cycle's
        operation: it keeps the print phase's blackboard, and in simulation
        starts from the belief world, which syncs the simulation to it.
  """

  config: AppConfig
  run_options: dict[str, Any]


def build_print_phase_tree(
  solution: deployments.Solution,
  config: AppConfig,
  targets: dict,
  after_job_id: int | None = None,
) -> bt.BehaviorTree:
  """The print phase's tree."""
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
    solution, targets, f"{model_wait.result.model.file_name}", config
  )
  return bt.BehaviorTree(
    name="Print phase", root=bt.Sequence(children=[prepare, ready, create])
  )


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
  targets = printed_targets.load_targets(find_file(config.printer.targets_file))
  tree = build_print_phase_tree(solution, config, targets, after_job_id)
  logging.info("Waiting for the printer's job model and the cooled bed...")
  solution.executive.run(tree)
  logging.info("The print phase is done; the part is in the world")
  run_options: dict[str, Any] = {"keep_blackboard": True}
  if solution.is_simulated:
    # The part exists only in the belief world: start the cycle from it, so that
    # the simulation is synced to match.
    run_options["start_from_world_state"] = worlds.EditWorldId.BELIEF
  return PrintPhase(
    printed_targets.config_for_printed_part(config), run_options
  )
