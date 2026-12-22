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
from intrinsic.assets import id_utils
from intrinsic.executive.proto import run_metadata_pb2
from intrinsic.solutions import deployments, worlds

from src.behaviors.machine_tending_bt import (
  build_machine_tending_behavior_tree,
)
from src.behaviors.open_door import build_door_cycle_nodes
from src.core.config import CYCLE_STAGES, AppConfig, load_app_config
from src.core.infeed import (
  InfeedMode,
  InfeedStrategy,
  KnownPoseInfeedStrategy,
  PerceptionInfeedStrategy,
)
from src.core.types import GraspPlannerType, SimulationMode
from src.hardware.grasp_planners import create_grasp_planner
from src.hardware.gripper import build_gripper
from src.hardware.known_pose import KnownPoseVision
from src.hardware.machine import DioCncMachine
from src.hardware.robot import Robot
from src.hardware.vision import OrbbecVision, VisionInterface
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
_STOP_AFTER = flags.DEFINE_enum(
  "stop_after",
  None,
  list(CYCLE_STAGES),
  "Optional last stage of the cycle: it ends after this one, for example "
  "'load' to grasp at the infeed and release at the machine (A in the reBot "
  "cell) without the way back. Unset takes the config's cycle.stop_after "
  "(none there either runs the whole cycle); 'return' runs the whole cycle.",
)
_OUTFEED_SPOT = flags.DEFINE_integer(
  "outfeed_spot",
  0,
  "Which spot of the config's 'outfeed' line the cycle releases the part at "
  "(from 0). Ignored when the config has no 'outfeed' section.",
  lower_bound=0,
)
_SAVE_PROCESS = flags.DEFINE_string(
  "save_process",
  None,
  "Store the tree on the solution as a Process asset with this id (for "
  "example 'ai.omts.rebot_pick') instead of running it; it then starts from "
  "the frontend or inctl with no host process. A deploy removes it: store it "
  "again after each deploy.",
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
  outfeed_spot: int = 0,
  reset_sim: bool = False,
  stop_after: str | None = None,
  save_process_id: str | None = None,
) -> None:
  """Connects to the solution deployment and executes the machine tending BT,
  or stores it as a Process asset (`save_process_id`).

  Args:
      solution_address: gRPC endpoint of the running SBL solution deployment.
      config: Validated cell configuration dataclass.
      simulation_mode: Optional executive execution mode override.
      num_cycles_override: Optional cycle count override (1 = single cycle,
        >1 = finite bt.Loop, <=0 = continuous bt.Loop).
      grasp_planner_override: Optional grasp planner backend override, taking
        precedence over `config.grasp`.
      outfeed_spot: Which spot of `config.outfeed` the cycle releases at.
      reset_sim: Start the run from the belief world, which first resets the
        simulation to it. Ignored, with a warning, on a cluster that is not
        simulated.
      stop_after: Optional last stage of the cycle (`CYCLE_STAGES`); `None`
        takes the config's `cycle.stop_after`.
  """
  if save_process_id is not None:
    if not id_utils.is_id(save_process_id):
      raise ValueError(
        f"--save_process wants an asset id such as 'ai.omts.rebot_pick', got"
        f" {save_process_id!r}"
      )
    if simulation_mode is not None or reset_sim:
      raise ValueError(
        "--simulation_mode and --reset_sim are for a run; --save_process only"
        " stores the tree"
      )
  logging.info(
    "Connecting to Intrinsic solution at %s (cell: %s)...",
    solution_address,
    config.cell_name,
  )
  solution = deployments.connect(address=solution_address)

  gripper = build_gripper(solution, config.gripper)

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
  infeed_mode = InfeedMode(config.vision.infeed_mode)
  vision: VisionInterface
  infeed_strategy: InfeedStrategy
  if infeed_mode == InfeedMode.PERCEPTION:
    vision = OrbbecVision(
      solution=solution,
      config=config.vision,
    )
    infeed_strategy = PerceptionInfeedStrategy(
      config=config.vision,
      view_frame_name=config.frames.view_frame,
    )
  elif infeed_mode == InfeedMode.KNOWN_POSE:
    vision = KnownPoseVision(solution=solution, config=config.vision)
    infeed_strategy = KnownPoseInfeedStrategy()
  else:
    raise ValueError(
      f"Unsupported infeed_mode '{config.vision.infeed_mode}'. Only "
      f"'{InfeedMode.PERCEPTION.value}' and '{InfeedMode.KNOWN_POSE.value}' "
      "are currently supported."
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
    outfeed_spot=outfeed_spot,
    stop_after=stop_after,
    door_nodes=(
      build_door_cycle_nodes(solution, robot, config)
      if config.cycle.with_door
      else None
    ),
  )

  if save_process_id is not None:
    # Step 6 of research/REAL_ARM_CLUSTER_PICK.md: the same tree, stored on
    # the solution, so the executive runs it with no host process attached.
    tree.set_asset_metadata(
      id=save_process_id,
      vendor="OMTS",
      doc=f"The {config.cell_name} cell's machine-tending tree, built by"
      " omts_app from its config.",
    )
    solution.processes.save(tree)
    logging.info(
      "Stored the tree as process %s; it is not run. A deploy removes it.",
      save_process_id,
    )
    return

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
  run_kwargs = {"simulation_mode": exec_sim_mode}
  if reset_sim:
    if solution.is_simulated:
      # Starting from the belief world resets Gazebo to it first; without a
      # start state the run goes on in the simulation as it is.
      run_kwargs["start_from_world_state"] = worlds.EditWorldId.BELIEF
    else:
      logging.warning("--reset_sim is ignored: the cluster is not simulated.")
  solution.executive.run(tree, **run_kwargs)
  _raise_if_not_completed(solution)


def _raise_if_not_completed(solution: deployments.Solution) -> None:
  """Raises if the finished operation was canceled or suspended.

  `executive.run` blocks until the operation reaches any final state and raises
  only when it FAILED, so a run that someone canceled or suspended returns
  normally, as if it had succeeded.
  """
  state = solution.executive.operation.metadata.operation_state
  if state in (
    run_metadata_pb2.RunMetadata.CANCELED,
    run_metadata_pb2.RunMetadata.SUSPENDED,
  ):
    raise RuntimeError(
      "The behavior tree did not complete: the operation ended "
      f"{run_metadata_pb2.RunMetadata.State.Name(state)}."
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
    outfeed_spot=_OUTFEED_SPOT.value,
    reset_sim=_RESET_SIM.value,
    stop_after=_STOP_AFTER.value,
    save_process_id=_SAVE_PROCESS.value,
  )


if __name__ == "__main__":
  app.run(main)
