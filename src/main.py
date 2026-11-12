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

"""Main application entrypoint for the Open Machine Tending Solution."""

import itertools
from collections.abc import Sequence

from absl import app, flags, logging
from intrinsic.solutions import deployments, worlds

from src.behaviors.machine_tending_bt import build_machine_tending_behavior_tree
from src.core.config import AppConfig, load_app_config
from src.core.infeed import (
  InfeedMode,
  PerceptionInfeedStrategy,
)
from src.core.types import GraspPlannerType, SimulationMode
from src.hardware.grasp_planners import create_grasp_planner
from src.hardware.gripper import (
  DioGripper,
  GripperInterface,
  PinchGripper,
  RobotiqGripper,
)
from src.hardware.machine import DioCncMachine
from src.hardware.robot import Robot
from src.hardware.vision import OrbbecVision
from src.utils.execution_utils import to_executive_simulation_mode
from src.utils.part_rotation import part_configs, place_parts

_CONFIG = flags.DEFINE_string(
  "config",
  "configs/omts/app_config.yaml",
  "Path to the cell YAML configuration file.",
)
_ADDRESS = flags.DEFINE_string(
  "address",
  "localhost:17080",
  "gRPC address of the running SBL solution deployment.",
)
_SIMULATION_MODE = flags.DEFINE_enum_class(
  "simulation_mode",
  None,
  SimulationMode,
  "Executive execution mode override: 'reality', 'preview', or 'fast_preview'.",
)
_NUM_CYCLES = flags.DEFINE_integer(
  "num_cycles",
  None,
  "Optional override for number of cycles (1 = single, >1 = finite Loop, <=0 = continuous Loop).",
)
_GRASP_PLANNER = flags.DEFINE_enum_class(
  "grasp_planner",
  None,
  GraspPlannerType,
  "Optional override for the grasp planner backend, taking precedence over "
  "the 'grasp' section of the cell config.",
)


def run_machine_tending_pipeline(
  solution_address: str,
  config: AppConfig,
  simulation_mode: SimulationMode | None = None,
  num_cycles_override: int | None = None,
  grasp_planner_override: GraspPlannerType | None = None,
) -> None:
  """Connects to the solution deployment and executes the machine tending BT.

  Args:
      solution_address: gRPC endpoint of the running SBL solution deployment.
      config: Validated cell configuration dataclass.
      simulation_mode: Optional executive execution mode override.
      num_cycles_override: Optional cycle count override (1 = single cycle,
        >1 = finite bt.Loop, <=0 = continuous bt.Loop).
      grasp_planner_override: Optional grasp planner backend override, taking
        precedence over `config.grasp`.
  """
  logging.info(
    "Connecting to Intrinsic solution at %s (cell: %s)...",
    solution_address,
    config.cell_name,
  )
  solution = deployments.connect(address=solution_address)

  gripper: GripperInterface
  if config.gripper.type == "dio":
    gripper = DioGripper(
      solution=solution,
      config=config.gripper,
    )
  elif config.gripper.type == "pinch":
    gripper = PinchGripper(
      solution=solution,
      config=config.gripper,
    )
  else:
    gripper = RobotiqGripper(
      solution=solution,
      config=config.gripper,
    )

  robot = Robot(
    solution=solution,
    config=config.robot,
  )
  machine = (
    DioCncMachine(
      solution=solution,
      config=config.machine,
    )
    if config.machine is not None
    else None
  )
  vision = OrbbecVision(
    solution=solution,
    config=config.vision,
  )

  infeed_mode = InfeedMode(config.vision.infeed_mode)
  if infeed_mode != InfeedMode.PERCEPTION:
    raise ValueError(
      f"Unsupported infeed_mode '{config.vision.infeed_mode}'. Only "
      f"'{InfeedMode.PERCEPTION.value}' is currently supported."
    )
  infeed_strategy = PerceptionInfeedStrategy(
    config=config.vision,
    view_frame_name=config.frames.view_frame,
  )

  planner_type = (
    grasp_planner_override
    if grasp_planner_override is not None
    else config.grasp.planner_type
  )
  grasp_planner = create_grasp_planner(
    planner_type=planner_type,
    solution=solution,
    config=config.grasp,
    tool_object_name=config.robot.tool_object_name,
  )

  exec_sim_mode = to_executive_simulation_mode(simulation_mode)
  if config.parts:
    _run_part_rotation(
      solution=solution,
      config=config,
      robot=robot,
      gripper=gripper,
      machine=machine,
      grasp_planner=grasp_planner,
      simulation_mode=exec_sim_mode,
      rounds=(
        num_cycles_override
        if num_cycles_override is not None
        else config.cycle.num_cycles
      ),
    )
    return

  tree = build_machine_tending_behavior_tree(
    robot=robot,
    gripper=gripper,
    machine=machine,
    vision=vision,
    infeed_strategy=infeed_strategy,
    config=config,
    num_cycles_override=num_cycles_override,
    grasp_planner=grasp_planner,
  )

  num_cycles = (
    num_cycles_override
    if num_cycles_override is not None
    else config.cycle.num_cycles
  )
  logging.info(
    "Executing machine tending Behavior Tree (cycles=%d, grasp_planner=%s)...",
    num_cycles,
    planner_type.value,
  )
  solution.executive.run(tree, simulation_mode=exec_sim_mode)


def _run_part_rotation(
  solution,
  config: AppConfig,
  robot: Robot,
  gripper: GripperInterface,
  machine,
  grasp_planner,
  simulation_mode,
  rounds: int,
) -> None:
  """Takes each of `config.parts` in turn, `rounds` times round.

  The bed holds one part at a time. Before each part's cycle it is put on the
  bed and the others are parked in the belief world, and the run starts from
  the belief world so the simulation follows (`start_from_world_state`). This
  is several `executive.run` calls, one per part and round, not one tree.

  Args:
      solution: Connected deployment.
      config: Cell configuration with `parts`.
      robot: Robot adapter.
      gripper: Gripper adapter.
      machine: Machine adapter, or None.
      grasp_planner: Grasp planner, or None for the cuboid-centre default.
      simulation_mode: Executive simulation mode, or None.
      rounds: Passes through the parts; `<= 0` for continuous.
  """
  trees = []
  for part_config in part_configs(config):
    trees.append(
      build_machine_tending_behavior_tree(
        robot=robot,
        gripper=gripper,
        machine=machine,
        vision=OrbbecVision(solution=solution, config=part_config.vision),
        infeed_strategy=PerceptionInfeedStrategy(
          config=part_config.vision,
          view_frame_name=part_config.frames.view_frame,
        ),
        config=part_config,
        num_cycles_override=1,
        grasp_planner=grasp_planner,
        tree_name=f"Cycle: {part_config.cycle.workpiece_id}",
      )
    )
  names = [part.workpiece_id for part in config.parts]
  logging.info(
    "Taking %d parts in turn, %s round(s): %s",
    len(names),
    rounds if rounds > 0 else "continuous",
    ", ".join(names),
  )
  for round_index in (
    itertools.count(1) if rounds <= 0 else range(1, rounds + 1)
  ):
    for index, tree in enumerate(trees):
      logging.info("Round %d: %s", round_index, names[index])
      place_parts(
        solution.world, config.frames.parent_object, config.parts, index
      )
      solution.executive.run(
        tree,
        simulation_mode=simulation_mode,
        start_from_world_state=worlds.EditWorldId.BELIEF,
      )


def main(argv: Sequence[str]) -> None:
  """Parses CLI flags and launches the OMTS machine tending pipeline.

  Args:
      argv: Non-flag command-line arguments passed by `absl.app`.

  Raises:
      app.UsageError: If unexpected positional arguments are provided.
  """
  if len(argv) > 1:
    raise app.UsageError("Too many command-line arguments.")
  config = load_app_config(_CONFIG.value)
  run_machine_tending_pipeline(
    solution_address=_ADDRESS.value,
    config=config,
    simulation_mode=_SIMULATION_MODE.value,
    num_cycles_override=_NUM_CYCLES.value,
    grasp_planner_override=_GRASP_PLANNER.value,
  )


if __name__ == "__main__":
  app.run(main)
