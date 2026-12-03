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

from collections.abc import Sequence

from absl import app, flags, logging
from intrinsic.solutions import deployments, worlds

from src import printed_part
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
_RESET_SIM = flags.DEFINE_boolean(
  "reset_sim",
  False,
  "Bring the simulation to the belief world before the run: Gazebo is reset "
  "to match the belief world, and the belief world stays as it is. Off by "
  "default, so a run continues from where the last one left the simulation. "
  "Ignored on a cluster that is not simulated.",
)
_NUM_CYCLES = flags.DEFINE_integer(
  "num_cycles",
  None,
  "Optional override for number of cycles (1 = single, >1 = finite Loop, <=0 = continuous Loop).",
)
_WAIT_FOR_PRINT = flags.DEFINE_bool(
  "wait_for_print",
  False,
  "Before the cycle, wait for the printer's job, register the pose estimator "
  "of the preloaded part its file names, wait for the cooled bed and, in "
  "simulation, put that part on the bed. Needs the 'printer' config section "
  "(research/HANDOFF.md, step 5g).",
)
_AFTER_JOB_ID = flags.DEFINE_integer(
  "after_job_id",
  None,
  "With --wait_for_print: ignore printer jobs up to this id.",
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
  wait_for_print: bool = False,
  after_job_id: int | None = None,
  reset_sim: bool = False,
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
      wait_for_print: Run the print phase first (`src/printed_part.py`): the
        cycle then runs for the part the printer's job names.
      after_job_id: With `wait_for_print`, ignore printer jobs up to this id.
      reset_sim: Start the run from the belief world, which first resets the
        simulation to it. Ignored, with a warning, on a cluster that is not
        simulated.
  """
  logging.info(
    "Connecting to Intrinsic solution at %s (cell: %s)...",
    solution_address,
    config.cell_name,
  )
  solution = deployments.connect(address=solution_address)
  run_options: dict = {}
  if wait_for_print:
    phase = printed_part.run_print_phase(solution, config, after_job_id)
    config, run_options = phase.config, phase.run_options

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

  exec_sim_mode = to_executive_simulation_mode(simulation_mode)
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
  run_kwargs: dict = {"simulation_mode": exec_sim_mode, **run_options}
  if reset_sim:
    if solution.is_simulated:
      # Starting from the belief world resets Gazebo to it first; without a
      # start state the run goes on in the simulation as it is. (With
      # --wait_for_print the print phase has already asked for the same.)
      run_kwargs["start_from_world_state"] = worlds.EditWorldId.BELIEF
    else:
      logging.warning("--reset_sim is ignored: the cluster is not simulated.")
  solution.executive.run(tree, **run_kwargs)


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
    wait_for_print=_WAIT_FOR_PRINT.value,
    after_job_id=_AFTER_JOB_ID.value,
    reset_sim=_RESET_SIM.value,
  )


if __name__ == "__main__":
  app.run(main)
