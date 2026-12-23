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

"""Infeed part localization and picking subtree."""

import math
from collections.abc import Sequence

from intrinsic.solutions import behavior_tree as bt

from src.behaviors.motions import (
  create_move_to_frame_task,
  create_relative_retract_task,
  create_seated_approach_tasks,
)
from src.core.config import AppConfig
from src.core.infeed import InfeedMode, InfeedStrategy, PerceptionInfeedStrategy
from src.core.types import GraspPlannerType
from src.hardware.grasping import GraspPlannerInterface
from src.hardware.gripper import GripperInterface
from src.hardware.machine import CncMachineInterface
from src.hardware.robot import Robot
from src.hardware.vision import VisionInterface


def _build_back_out(
  robot: Robot,
  gripper: GripperInterface,
  config: AppConfig,
  workpiece_object_name: str,
  collision_pairs: list[tuple[str, str]],
) -> bt.Node:
  """After a failure anywhere from the pre-grasp to the lift: release, back
  off, go to the view, and fail the pick (step 4 of
  research/REAL_ARM.md).

  The arm can be anywhere from the view to the grasp, so the back-off is along
  the tool's -Z, the way it came in, by the approach distance, rather than to
  a frame. The view, not home: in step 7e home from the bed failed to plan,
  and home from the view ran.
  """
  view = config.frames.view_frame
  parent = config.frames.parent_object
  return bt.Sequence(
    name="Back Out to the View",
    children=[
      gripper.build_open_task(name="Back Out: Open Gripper"),
      # The part may have been attached before the failure (the lift).
      bt.Fallback(
        name=f"Back Out: Detach {workpiece_object_name} (best effort)",
        children=[
          robot.build_detach_object_task(
            object_name=workpiece_object_name,
            name=f"Back Out: Detach {workpiece_object_name}",
          ),
          bt.Sequence(name="Back Out: Nothing Attached", children=[]),
        ],
      ),
      create_relative_retract_task(
        robot,
        config.cycle.approach_offset_z,
        excluded_collision_pairs=collision_pairs,
        task_name=(
          "Back Out: Linear Retract"
          f" ({config.cycle.approach_offset_z * 100:.1f} cm, -Z Tool)"
        ),
      ),
      create_move_to_frame_task(
        robot=robot,
        frame_name=view,
        parent_object=parent,
        motion_type="ANY",
        task_name=f"Back Out: Move to View ({parent}/{view})",
      ),
      bt.Fail(
        failure_message=(
          "The pick failed between the pre-grasp and the lift; the arm backed "
          "out to the view with the jaws open"
        ),
        name="Pick Failed",
      ),
    ],
  )


def lift_offset(
  lift_m: float, tilt_degrees: float, approach_offset_z: float
) -> tuple[float, float, float]:
  """The grasp frame's offset that lifts the tool `lift_m` straight up.

  The grasp is pitched `tilt_degrees` from vertical about the tool's y axis, so
  world-up is (sin t, 0, -cos t) in the tool frame.

  Raises:
      ValueError: `lift_m` is negative or not finite, or above the pre-grasp's
        own height over the grasp (`approach_offset_z * cos t`): the retract to
        the pre-grasp, which follows the lift, would then move the part down.
  """
  tilt = math.radians(tilt_degrees)
  highest = approach_offset_z * math.cos(tilt)
  if not 0.0 <= lift_m <= highest:  # False for NaN
    raise ValueError(
      f"cycle.lift_after_grasp_m must be in [0, {highest:.4f}] m"
      f" (approach_offset_z {approach_offset_z} m at a {tilt_degrees:g} deg"
      f" tilt), got {lift_m}: above it, the retract to the pre-grasp would"
      " lower the part."
    )
  return (lift_m * math.sin(tilt), 0.0, -lift_m * math.cos(tilt))


def build_grasp_and_retract_tasks(
  robot: Robot,
  gripper: GripperInterface,
  config: AppConfig,
  *,
  lift_m: float = 0.0,
  exit_frames: Sequence[str] = (),
  post_grasp_lift_m: float = 0.0,
) -> list[bt.Node]:
  """Opens, approaches and grasps the located part, and retracts with it.

  Steps 4 to 8 of `build_pick_from_infeed_subtree`: the `pre_grasp` and `grasp`
  frames must already be on the part. With `lift_m` the held part first goes
  straight up by that much (one LINEAR move, the tool's orientation kept), to
  unstick a print from its sheet before anything moves sideways. With 0 there is
  no such node. With `exit_frames` the held part leaves through those frames
  of the parent object instead, one LINEAR move each, and neither the lift nor
  the retract to the pre-grasp is used. With `post_grasp_lift_m` the held part
  leaves by going that far straight up in the parent object (+Z, one LINEAR
  relative move) to the post-grasp pose, in place of the retract to the
  pre-grasp; it excludes `lift_m` and `exit_frames`.

  Raises:
      ValueError: `lift_m` is out of range (see `lift_offset`), or the lift's
        start is not the published cuboid-center grasp, so its direction or
        distance would be wrong.
  """
  parent_object = config.frames.parent_object
  pregrasp_frame_name = config.frames.pregrasp_frame
  grasp_frame_name = config.frames.grasp_frame
  workpiece_object_name = config.cycle.workpiece_id

  tasks: list[bt.Node] = [gripper.build_open_task(name="Open Gripper")]

  tool_to_workpiece_collision_pair = (
    config.robot.tool_object_name,
    workpiece_object_name,
  )
  enclosure_to_workpiece_collision_pair = (
    config.robot.enclosure_object_name,
    workpiece_object_name,
  )

  approach_collision_pairs = [tool_to_workpiece_collision_pair]
  post_attach_collision_pairs = [tool_to_workpiece_collision_pair]
  if config.robot.enclosure_object_name:
    # Perception moves the workpiece onto its support at the estimated pose,
    # which can sit a fraction of a millimetre inside it; that contact is not
    # a collision the approach has to avoid.
    approach_collision_pairs.append(enclosure_to_workpiece_collision_pair)
    post_attach_collision_pairs.append(enclosure_to_workpiece_collision_pair)
  for support in config.cycle.workpiece_support_objects:
    approach_collision_pairs.append((support, workpiece_object_name))
    post_attach_collision_pairs.append((support, workpiece_object_name))

  pregrasp_task = create_move_to_frame_task(
    robot=robot,
    frame_name=pregrasp_frame_name,
    parent_object=parent_object,
    motion_type="ANY",
    excluded_collision_pairs=approach_collision_pairs,
    task_name=(
      f"Move to Dynamic Pre-Grasp ({parent_object}/{pregrasp_frame_name})"
    ),
  )
  approach_tasks = create_seated_approach_tasks(
    robot=robot,
    frame_name=grasp_frame_name,
    parent_object=parent_object,
    touchdown=config.pick_touchdown,
    config=config,
    label="Infeed Pick",
    excluded_collision_pairs=approach_collision_pairs,
  )

  lift: list[bt.Node] = []
  if lift_m and exit_frames:
    raise ValueError("lift_m and exit_frames exclude each other")
  if post_grasp_lift_m < 0.0 or not math.isfinite(post_grasp_lift_m):
    raise ValueError(
      f"post_grasp_lift_m must be finite and >= 0, got {post_grasp_lift_m}"
    )
  if post_grasp_lift_m and (lift_m or exit_frames):
    raise ValueError(
      "post_grasp_lift_m excludes lift_m and exit_frames (cycle."
      "post_grasp_lift_meters and cycle.lift_after_grasp_m are both set)"
    )
  if lift_m:
    if (
      config.grasp.planner_type != GraspPlannerType.CUBOID_CENTER
      or config.cycle.retract_distance_meters > 0.0
    ):
      raise ValueError(
        "cycle.lift_after_grasp_m needs the cuboid_center planner (it fixes"
        " the tool's tilt) and cycle.retract_distance_meters 0 (the part is"
        " grasped at the grasp frame)."
      )
    offset = lift_offset(
      lift_m,
      config.grasp.approach_tilt_degrees,
      config.cycle.approach_offset_z,
    )
    lift.append(
      create_move_to_frame_task(
        robot=robot,
        frame_name=grasp_frame_name,
        parent_object=parent_object,
        motion_type="LINEAR",
        target_frame_offset=(offset, (0.0, 0.0, 0.0, 1.0)),
        excluded_collision_pairs=post_attach_collision_pairs,
        task_name=f"Lift the Part {lift_m * 1000:.0f} mm Straight Up",
      )
    )

  close_task = gripper.build_close_task(name="Close Gripper (Grasp Part)")
  attach_task = robot.build_attach_object_task(
    object_name=workpiece_object_name,
    name=f"Attach {workpiece_object_name} to Gripper",
  )
  if exit_frames:
    # Each a straight line, the tool's orientation kept: the frames are the
    # caller's, e.g. straight up and then level out of a printer.
    leave = [
      create_move_to_frame_task(
        robot=robot,
        frame_name=frame,
        parent_object=parent_object,
        motion_type="LINEAR",
        excluded_collision_pairs=post_attach_collision_pairs,
        task_name=f"Leave with the Part ({parent_object}/{frame}, LINEAR)",
      )
      for frame in exit_frames
    ]
  elif post_grasp_lift_m > 0.0:
    leave = [
      robot.build_move_relative_cartesian_task(
        translation=(0.0, 0.0, post_grasp_lift_m),
        motion_type="LINEAR",
        excluded_collision_pairs=post_attach_collision_pairs,
        reference_object=parent_object,
        name=(
          f"Lift to Post-Grasp ({post_grasp_lift_m * 100:.1f} cm up in"
          f" {parent_object})"
        ),
      )
    ]
  else:
    leave = [
      create_move_to_frame_task(
        robot=robot,
        frame_name=pregrasp_frame_name,
        parent_object=parent_object,
        motion_type="LINEAR",
        excluded_collision_pairs=post_attach_collision_pairs,
        task_name=(
          f"Retract to Dynamic Pre-Grasp ({parent_object}/{pregrasp_frame_name})"
        ),
      )
    ]

  if config.grasp.preplan:
    # The whole pick, planned in order with the jaws open, before the arm
    # leaves the view: a grasp the planner refuses fails here, not with the
    # arm partway in (research/REAL_ARM.md, the cluster pick).
    tasks.append(
      robot.build_preplan_task(
        [pregrasp_task, *approach_tasks, attach_task, *lift, *leave],
        name="Plan the Pick (Pre-Grasp, Approach, Lift)",
      )
    )

  arm_in: list[bt.Node] = [pregrasp_task, *approach_tasks, close_task]
  # The jaws stopped on the part, not on nothing; only grippers that can tell.
  check_hold = gripper.build_check_hold_task(
    name="Check the Gripper Holds the Part"
  )
  if check_hold is not None:
    arm_in.append(check_hold)
  arm_in.extend([attach_task, *lift, *leave])

  if config.grasp.back_out_on_failure:
    tasks.append(
      bt.Fallback(
        name="Pick, or Back Out to the View",
        children=[
          bt.Sequence(name="Pick the Part", children=arm_in),
          _build_back_out(
            robot,
            gripper,
            config,
            workpiece_object_name,
            post_attach_collision_pairs,
          ),
        ],
      )
    )
  else:
    tasks.extend(arm_in)
  return tasks


def build_pick_from_infeed_subtree(
  robot: Robot,
  gripper: GripperInterface,
  vision: VisionInterface,
  infeed_strategy: InfeedStrategy,
  config: AppConfig,
  machine: CncMachineInterface | None = None,
  grasp_planner: GraspPlannerInterface | None = None,
) -> bt.Node:
  """Builds the Behavior Tree subtree for locating and grasping a raw workpiece.

  Sequence:
  1. If `machine` is provided, open CNC door and vise sequentially prior to
     robot motion to avoid `lock_the_universe` resource conflicts.
  2. If `infeed_strategy.mode` is `PERCEPTION`, move to `view_frame` (`ANY`)
     and run the 3-step perception pipeline (capture RGB-D, estimate 6D pose
     via FoundationPose, and update the workpiece pose. If no `grasp_planner`
     is provided, update the cuboid-center `pre_grasp`/`grasp` frames too).
  3. If `grasp_planner` is provided, run it to plan the grasp on the localized
     workpiece and publish `pre_grasp`/`grasp` from the planned poses.
  4. Open gripper fingers. With `config.grasp.preplan`, plan steps 5 to 8
     (`ai.intrinsic.preplan_motion`, moving nothing) so the pick fails here,
     at the view, if any of its moves cannot be planned.
  5. Move tool to dynamic `pre_grasp` frame (`ANY`).
  6. Approach `grasp` standoff (`LINEAR`), perform compliant touchdown along
     tool +Z (`config.pick_touchdown`), and execute relative linear retract
     along tool -Z (`create_seated_approach_tasks`).
  7. Close gripper to grasp part, check it holds the part if the gripper can
     tell (`build_check_hold_task`), and attach workpiece entity to gripper in
     the belief world. With `config.cycle.lift_after_grasp_m`, first lift it
     straight up.
  8. Retract arm linearly back up to `pre_grasp` (`LINEAR`), or, with
     `cycle.post_grasp_lift_meters`, lift the part straight up that far in
     `parent_object` to the post-grasp pose (`LINEAR`), pulling a printed part
     off its bed instead of dragging it along a tilted approach.
  With `config.grasp.preplan` steps 4-8 are planned first, and with
  `config.grasp.back_out_on_failure` a failure in them backs out to the view.

  Args:
      robot: Robot controller adapter.
      gripper: End-effector gripper adapter.
      vision: Vision/perception adapter.
      infeed_strategy: Infeed strategy model (`PerceptionInfeedStrategy`).
      config: Validated application configuration dataclass.
      machine: Optional CNC machine adapter to prepare prior to pick.
      grasp_planner: Optional grasp planner. `None` selects the built-in
        cuboid-center behaviour, where the perception pipeline publishes the
        grasp frames itself.

  Returns:
      Behavior tree sequence executing the infeed pick pipeline.

  Raises:
      ValueError: If a grasp planner is supplied without perception infeed
        (a planner localizes the grasp *on* a workpiece whose pose is
        already known, so it cannot substitute for locating the part), or
        `grasp.preplan` is set with force sensing.
  """
  parent_object = config.frames.parent_object
  view_frame_name = config.frames.view_frame
  pregrasp_frame_name = config.frames.pregrasp_frame
  grasp_frame_name = config.frames.grasp_frame
  approach_offset_z = config.cycle.approach_offset_z
  workpiece_object_name = config.cycle.workpiece_id

  is_perception_infeed = infeed_strategy.mode == InfeedMode.PERCEPTION
  # Both localize the part and publish the grasp frames through the vision
  # adapter; only perception moves to `view` and captures.
  is_localized_infeed = is_perception_infeed or (
    infeed_strategy.mode == InfeedMode.KNOWN_POSE
  )
  for name in ("preplan", "back_out_on_failure"):
    if getattr(config.grasp, name) and config.robot.force_sensing:
      raise ValueError(
        f"grasp.{name} needs robot.force_sensing: false; it does not handle "
        "a compliant touchdown (move_to_contact)."
      )
  if grasp_planner is not None and not is_localized_infeed:
    raise ValueError(
      f"Grasp planning requires infeed mode "
      f"'{InfeedMode.PERCEPTION.value}' or '{InfeedMode.KNOWN_POSE.value}'. "
      f"A planner localizes the grasp on the workpiece, not the workpiece "
      f"itself, so the part's pose must be known first."
    )

  tasks: list[bt.Node] = []

  if machine is not None:
    tasks.extend(
      [
        machine.build_open_door_task(name="Open CNC Door"),
        machine.build_open_vise_task(name="Open CNC Vise"),
      ]
    )

  if is_perception_infeed:
    if not isinstance(infeed_strategy, PerceptionInfeedStrategy):
      raise TypeError(
        "InfeedMode.PERCEPTION requires a PerceptionInfeedStrategy instance."
      )

    tasks.extend(
      [
        create_move_to_frame_task(
          robot=robot,
          frame_name=view_frame_name,
          parent_object=parent_object,
          motion_type="ANY",
          task_name=f"Move to View Frame ({parent_object}/{view_frame_name})",
        ),
        gripper.build_close_task(name="Close Gripper (Clear View)"),
      ]
    )

  if is_localized_infeed:
    tasks.extend(
      [
        vision.build_perception_and_spawn_task(
          approach_offset_z=approach_offset_z,
          parent_object=parent_object,
          pregrasp_frame_name=pregrasp_frame_name,
          grasp_frame_name=grasp_frame_name,
          tool_object_name=config.robot.tool_object_name,
          tool_frame_name=config.robot.tool_frame_name,
          publish_grasp_frames=grasp_planner is None,
          approach_tilt_degrees=config.grasp.approach_tilt_degrees,
          yaw_symmetry_degrees=config.grasp.yaw_symmetry_degrees,
          name=(
            "Perception & Dynamic Grasp Frame Update Pipeline"
            if is_perception_infeed
            else "Known-Pose Grasp Frame Update"
          ),
        ),
      ]
    )

  if grasp_planner is not None:
    tasks.append(
      grasp_planner.build_plan_grasp_task(
        workpiece_object_name=workpiece_object_name,
        parent_object=parent_object,
        grasp_frame_name=grasp_frame_name,
        pregrasp_frame_name=pregrasp_frame_name,
      )
    )

  tasks.extend(
    build_grasp_and_retract_tasks(
      robot,
      gripper,
      config,
      lift_m=config.cycle.lift_after_grasp_m,
      post_grasp_lift_m=config.cycle.post_grasp_lift_meters,
    )
  )

  return bt.Sequence(name="1. Infeed Pick Subtree", children=tasks)
