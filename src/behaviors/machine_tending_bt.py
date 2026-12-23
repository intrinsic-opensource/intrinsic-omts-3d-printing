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

"""Master Behavior Tree builder for the Open Machine Tending Solution."""

from intrinsic.solutions import behavior_tree as bt

from src.behaviors.load_machine import build_load_machine_subtree
from src.behaviors.machining import build_machining_handshake_subtree
from src.behaviors.outfeed import build_release_to_outfeed_subtree
from src.behaviors.pick import build_pick_from_infeed_subtree
from src.behaviors.return_infeed import build_return_to_infeed_subtree
from src.behaviors.unload_machine import build_unload_machine_subtree
from src.core.config import CYCLE_STAGES, AppConfig
from src.core.infeed import InfeedStrategy
from src.hardware.grasping import GraspPlannerInterface
from src.hardware.gripper import GripperInterface
from src.hardware.machine import CncMachineInterface
from src.hardware.robot import Robot
from src.hardware.vision import VisionInterface


def build_machine_tending_behavior_tree(
  robot: Robot,
  gripper: GripperInterface,
  machine: CncMachineInterface | None,
  vision: VisionInterface,
  infeed_strategy: InfeedStrategy,
  config: AppConfig,
  num_cycles_override: int | None = None,
  grasp_planner: GraspPlannerInterface | None = None,
  tree_name: str = "OMTS Machine Tending Master Cycle",
  outfeed_spot: int = 0,
  stop_after: str | None = None,
  door_nodes: tuple[bt.Node, bt.Node] | None = None,
) -> bt.BehaviorTree:
  """Assembles the complete machine tending sequence into an SBL Behavior Tree.

  Orchestrates the entire multi-step cycle within a single Behavior Tree:
  1. Infeed pick: optional CNC door/vise prep, 6D vision pose estimation,
     compliant touchdown, 3 cm linear retract, grasp, and world attachment.
  2. Machine load: optional blended transit, compliant vise seating, clamping,
     release, world detachment, and linear retract.
  3. Machining handshake: standby outside enclosure, door close, cycle start
     pulse, and cycle completion wait.
  4. Machine unload: door/vise open, compliant touchdown to machined part,
     3 cm linear retract, grasp, world attachment, 3 cm linear lift clear of
     vise jaws, and linear extraction.
  5. Infeed return: optional blended transit, compliant placement on table,
     release, world detachment, linear retract, and return to view frame.
  With `config.cycle.home_joint_configuration`, each cycle (whole, or cut
  short by `stop_after`) ends with a move there (`ANY`).
  6. Wraps the cycle sequence in `bt.Loop` when `num_cycles > 1` (finite) or
     `num_cycles <= 0` (continuous).
  7. With `door_nodes` (`cycle.with_door`), opens the printer's door before
     the cycles (or the loop) and closes it after them, once each.
  8. If the config syncs joints from ICON (the real arm), and if the vision
     adapter has a registration (the reBot cell), runs them once, in that
     order, before everything else and ahead of any arm motion.

  Args:
      robot: Robot controller adapter.
      gripper: End-effector gripper adapter.
      machine: Optional CNC machine controller adapter (`None` for cells without
        a CNC enclosure/vise).
      vision: 3D camera perception adapter.
      infeed_strategy: Infeed acquisition strategy (Perception vs. Grid).
      config: Validated application configuration dataclass.
      num_cycles_override: Optional override for number of cycles to execute
        (1 = single sequence, >1 = finite Loop, <=0 = continuous Loop).
      grasp_planner: Optional grasp planner for the infeed pick. `None` selects
        the built-in cuboid-center behaviour, where the perception pipeline
        publishes the grasp frames itself.
      tree_name: Descriptive name for the Behavior Tree.
      outfeed_spot: With an `outfeed` config section, the spot the cycle
        releases the part at (from 0).
      stop_after: Optional last stage of the machine-tending cycle (one of
        `CYCLE_STAGES`): the cycle ends after it, for example `'load'` to
        grasp at the infeed and release at the machine (or A) without the way
        back. `None` takes `config.cycle.stop_after` (`None` there too runs
        the whole cycle). Not with an `outfeed` section.
      door_nodes: The door's opening and closing trees
        (`open_door.build_door_cycle_nodes`), needed when
        `config.cycle.with_door` is set and refused otherwise.

  Raises:
      ValueError: If `stop_after` is not one of `CYCLE_STAGES`, is set
        with an `outfeed` section, or shortens a cycle run more than once;
        if `door_nodes` does not match `config.cycle.with_door`; or if the
        door is closed after a cycle that ends with the part in the gripper
        (`stop_after` "pick" or "unload").

  Returns:
      Executable SBL BehaviorTree instance.
  """
  if (door_nodes is not None) != config.cycle.with_door:
    raise ValueError(
      "door_nodes are for a config with cycle.with_door, and such a config"
      f" needs them (with_door {config.cycle.with_door}, door_nodes"
      f" {'given' if door_nodes is not None else 'missing'})"
    )
  if stop_after is None:
    stop_after = config.cycle.stop_after
  if stop_after is not None and stop_after not in CYCLE_STAGES:
    raise ValueError(
      f"stop_after must be one of {CYCLE_STAGES}, got {stop_after!r}"
    )
  if door_nodes is not None and stop_after in ("pick", "unload"):
    # The closing tree starts by opening the gripper: it would drop the part
    # wherever the cycle left the arm, and the belief would keep it attached.
    raise ValueError(
      "cycle.with_door closes the door after the cycle; stop_after"
      f" {stop_after!r} leaves the part in the gripper. Stop after 'load' or"
      " later."
    )
  pick_subtree = build_pick_from_infeed_subtree(
    robot=robot,
    gripper=gripper,
    vision=vision,
    infeed_strategy=infeed_strategy,
    config=config,
    machine=machine,
    grasp_planner=grasp_planner,
  )

  num_cycles = (
    num_cycles_override
    if num_cycles_override is not None
    else config.cycle.num_cycles
  )

  cycle_sequence: bt.Node
  if stop_after not in (None, "return") and num_cycles != 1:
    raise ValueError(
      f"num_cycles {num_cycles} is not supported with stop_after"
      f" {stop_after!r}: the shortened cycle leaves the part away from the"
      " infeed, so the next cycle would pick from an empty infeed (and the"
      " belief world would still show the part there). Run one cycle."
    )
  if config.outfeed is not None and stop_after is not None:
    raise ValueError(
      f"stop_after {stop_after!r} is for the machine-tending cycle; an"
      " 'outfeed' cycle is a pick and a release already"
    )
  if config.outfeed is not None:
    if num_cycles != 1:
      raise ValueError(
        f"num_cycles {num_cycles} is not supported with an 'outfeed' section:"
        " a cycle releases at one spot, so a loop would repeat that spot with"
        " nothing on the bed. Run one cycle per spot (--outfeed_spot,"
        " research/tools:fill_outfeed), or remove the 'outfeed' section for"
        " the set-down-at-A cycle."
      )
    if not 0 <= outfeed_spot < len(config.outfeed.spots):
      raise ValueError(
        f"outfeed_spot {outfeed_spot} is outside the {len(config.outfeed.spots)}"
        " spot(s) of the config's 'outfeed' section"
      )
    cycle_sequence = bt.Sequence(
      name="Single Outfeed Cycle",
      children=[
        pick_subtree,
        build_release_to_outfeed_subtree(
          robot=robot,
          gripper=gripper,
          config=config,
          spot_index=outfeed_spot,
        ),
      ],
    )
  else:
    load_subtree = build_load_machine_subtree(
      robot=robot,
      gripper=gripper,
      machine=machine,
      config=config,
    )

    machining_subtree = build_machining_handshake_subtree(
      robot=robot,
      machine=machine,
      config=config,
    )

    unload_subtree = build_unload_machine_subtree(
      robot=robot,
      gripper=gripper,
      machine=machine,
      config=config,
    )

    return_subtree = build_return_to_infeed_subtree(
      robot=robot,
      gripper=gripper,
      config=config,
    )

    stages = [
      pick_subtree,
      load_subtree,
      machining_subtree,
      unload_subtree,
      return_subtree,
    ]
    if stop_after is not None:
      stages = stages[: CYCLE_STAGES.index(stop_after) + 1]
    cycle_sequence = bt.Sequence(
      name="Single Machine Tending Cycle", children=stages
    )

  home = config.cycle.home_joint_configuration
  if home is not None:
    cycle_sequence = bt.Sequence(
      name=f"Cycle, then {home}",
      children=[
        cycle_sequence,
        robot.build_move_joint_task(
          home, name=f"Move to {home} (End of Cycle)", motion_type="ANY"
        ),
      ],
    )

  root_node: bt.Node
  if num_cycles > 1:
    root_node = bt.Loop(
      max_times=num_cycles,
      do_child=cycle_sequence,
      name=f"Machine Tending Loop ({num_cycles} cycles)",
    )
  elif num_cycles <= 0:
    root_node = bt.Loop(
      max_times=0,
      do_child=cycle_sequence,
      name="Continuous Machine Tending Loop",
    )
  else:
    root_node = cycle_sequence

  if door_nodes is not None:
    # Once around the cycles: both door trees start and end at the door's
    # home, where the cycle starts and (with a home) ends. Any failure fails
    # the tree; one in the cycle leaves the door open.
    open_door, close_door = door_nodes
    root_node = bt.Sequence(
      name="Open door, tend, close door",
      children=[open_door, root_node, close_door],
    )

  # Once, before the arm moves. The joint sync first, so every plan starts
  # from where the arm is (after an E-stop, a fault recovery or a hand move).
  # Then the registration: a failed one (a training that can run for
  # minutes, and is not worth retrying blindly) should not leave the arm at
  # `view`, and it belongs to the run, not to each cycle.
  start = [
    (label, node)
    for label, node in (
      ("Sync Joints", robot.build_sync_joints_task()),
      ("Register Pose Estimator", vision.build_registration_task()),
    )
    if node is not None
  ]
  if start:
    root_node = bt.Sequence(
      name=", ".join(label for label, _ in start) + ", then Tend",
      children=[node for _, node in start] + [root_node],
    )

  return bt.BehaviorTree(name=tree_name, root=root_node)
