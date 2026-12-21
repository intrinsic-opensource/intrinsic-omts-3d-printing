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

"""Gripper hardware interfaces and implementations."""

import abc
from collections.abc import Sequence
from typing import Any

from intrinsic.hardware.gripper.eoat import eoat_service_pb2
from intrinsic.skills.proto import skills_pb2
from intrinsic.solutions import behavior_tree as bt

from src.core.config import GripperConfig
from src.hardware.robot import build_exclusion_collision_settings
from src.utils.math_utils import resolve_adio_resource
from src.utils.script_utils import create_dwell_task


class GripperInterface(abc.ABC):
  """Abstract interface for robotic end-effector gripping actions."""

  @abc.abstractmethod
  def build_open_task(self, name: str | None = None) -> bt.Node:
    """Builds a behavior tree task to open the gripper fingers."""
    raise NotImplementedError

  @abc.abstractmethod
  def build_close_task(self, name: str | None = None) -> bt.Node:
    """Builds a behavior tree task to close/grasp with the gripper."""
    raise NotImplementedError

  def build_check_hold_task(self, name: str | None = None) -> bt.Node | None:
    """Builds a task, run after a close onto a part, that fails unless the
    gripper holds it; None when this gripper cannot tell (the default)."""
    del name
    return None


class DioGripper(GripperInterface):
  """Digital I/O pneumatic or electrical gripper implementation."""

  def __init__(
    self,
    solution: Any,
    config: GripperConfig,
  ) -> None:
    """Initializes the DIO gripper adapter from GripperConfig.

    Args:
        solution: Connected SBL deployment instance.
        config: Scoped GripperConfig with DIO pin and output block settings.

    Raises:
        ValueError: If required DIO fields are missing from `config`.
    """
    if (
      config.dio_open_pin is None
      or config.dio_close_pin is None
      or config.dio_output_block_name is None
    ):
      raise ValueError(
        "DioGripper requires dio_open_pin, dio_close_pin, and "
        "dio_output_block_name in GripperConfig."
      )
    self._solution = solution
    self._open_pin: int = config.dio_open_pin
    self._close_pin: int = config.dio_close_pin
    self._output_block_name: str = config.dio_output_block_name
    self._device_name: str | None = config.dio_device_name
    self._dio_set_skill = solution.skills.ai.intrinsic.dio_set_output

  def _build_dio_task(
    self, active_pin: int, inactive_pin: int, task_name: str
  ) -> bt.Node:
    block_cls = getattr(
      getattr(
        getattr(self._dio_set_skill, "intrinsic_proto", None), "skills", None
      ),
      "DioOutputBlock",
      None,
    ) or getattr(self._dio_set_skill, "DioOutputBlock", None)

    kwargs: dict[str, Any] = {}
    adio_resource = resolve_adio_resource(self._solution, self._device_name)
    if adio_resource is not None:
      kwargs["adio"] = adio_resource

    if block_cls is not None:
      kwargs["dio_output_blocks"] = [
        block_cls(
          block_name=self._output_block_name,
          indices=[active_pin, inactive_pin],
          values=[True, False],
        )
      ]
    else:
      kwargs["dio_output_blocks"] = [
        {
          "block_name": self._output_block_name,
          "indices": [active_pin, inactive_pin],
          "values": [True, False],
        }
      ]
    return bt.Task(action=self._dio_set_skill(**kwargs), name=task_name)

  def build_open_task(self, name: str | None = None) -> bt.Node:
    """Builds a behavior tree task to open the DIO gripper."""
    task_name = name or "Open Gripper (DIO)"
    return self._build_dio_task(
      active_pin=self._open_pin,
      inactive_pin=self._close_pin,
      task_name=task_name,
    )

  def build_close_task(self, name: str | None = None) -> bt.Node:
    """Builds a behavior tree task to close the DIO gripper."""
    task_name = name or "Close Gripper (DIO)"
    return self._build_dio_task(
      active_pin=self._close_pin,
      inactive_pin=self._open_pin,
      task_name=task_name,
    )


class RobotiqGripper(GripperInterface):
  """Robotiq adaptive gripper controlled via gripper_cmd_skill."""

  def __init__(
    self,
    solution: Any,
    config: GripperConfig,
  ) -> None:
    """Initializes the Robotiq gripper adapter from GripperConfig.

    Args:
        solution: Connected SBL deployment instance.
        config: Scoped GripperConfig with finger joint and stroke positions.

    Raises:
        ValueError: If required Robotiq fields are missing from `config`.
    """
    if (
      config.joint_name is None
      or config.open_position is None
      or config.close_position is None
    ):
      raise ValueError(
        "RobotiqGripper requires joint_name, open_position, and "
        "close_position in GripperConfig."
      )
    self._solution = solution
    self._joint_name: str = config.joint_name
    self._open_position: float = config.open_position
    self._close_position: float = config.close_position
    self._action_name: str | None = config.action_name
    self._gripper_cmd_skill = solution.skills.ai.intrinsic.gripper_cmd_skill

  def build_open_task(self, name: str | None = None) -> bt.Node:
    """Builds a behavior tree task to open the gripper."""
    task_name = name or "Open Robotiq Gripper"
    command = self._gripper_cmd_skill.ai.intrinsic.JointState(
      name=[self._joint_name],
      position=[self._open_position],
    )
    kwargs: dict[str, Any] = {"command": command}
    if self._action_name is not None:
      kwargs["action_name"] = self._action_name
    action = self._gripper_cmd_skill(**kwargs)
    return bt.Task(action=action, name=task_name)

  def build_close_task(self, name: str | None = None) -> bt.Node:
    """Builds a behavior tree task to close/grasp with the gripper."""
    task_name = name or "Close Robotiq Gripper"
    command = self._gripper_cmd_skill.ai.intrinsic.JointState(
      name=[self._joint_name],
      position=[self._close_position],
    )
    kwargs: dict[str, Any] = {"command": command}
    if self._action_name is not None:
      kwargs["action_name"] = self._action_name
    action = self._gripper_cmd_skill(**kwargs)
    return bt.Task(action=action, name=task_name)


class PinchGripper(GripperInterface):
  """Discrete pinch gripper commanded by `ai.intrinsic.control_pinch_gripper`.

  The gripper is a hardware device whose service implements
  `intrinsic_proto.eoat.PinchGripper` (for example Intrinsic's pinch gripper
  realtime control service). The skill actuates the real or simulated gripper
  and moves the gripper's finger joints in the belief world to their closed or
  open limit.

  The skill returns as soon as the command is sent, so each grasp or release
  is followed by a dwell that lets the fingers finish moving. In Gazebo, a full
  stroke takes about 0.45 s and the grasped part is welded to the finger 0.5 s
  after contact.
  """

  DEFAULT_SETTLE_SECONDS = 1.5

  def __init__(
    self,
    solution: Any,
    config: GripperConfig,
  ) -> None:
    """Initializes the pinch gripper adapter from GripperConfig.

    Args:
        solution: Connected SBL deployment instance.
        config: Scoped GripperConfig naming the gripper hardware device.

    Raises:
        ValueError: If `resource_name` is missing from `config`.
    """
    if config.resource_name is None:
      raise ValueError("PinchGripper requires resource_name in GripperConfig.")
    self._solution = solution
    self._resource_name: str = config.resource_name
    self._settle_seconds: float = (
      self.DEFAULT_SETTLE_SECONDS
      if config.settle_seconds is None
      else config.settle_seconds
    )
    self._control_skill = solution.skills.ai.intrinsic.control_pinch_gripper

  def _build_task(self, command: dict[str, Any], task_name: str) -> bt.Node:
    action = self._control_skill(
      pinch_gripper=self._solution.resources[self._resource_name],
      **command,
    )
    task = bt.Task(action=action, name=task_name)
    if self._settle_seconds <= 0.0:
      return task
    return bt.Sequence(
      name=task_name,
      children=[
        task,
        create_dwell_task(
          self._settle_seconds,
          task_name=f"{task_name}: settle ({self._settle_seconds:g} s)",
        ),
      ],
    )

  def build_open_task(self, name: str | None = None) -> bt.Node:
    """Builds a behavior tree task to open (release) the pinch gripper."""
    return self._build_task(
      {"release": eoat_service_pb2.ReleaseRequest()},
      name or "Open Pinch Gripper",
    )

  def build_close_task(self, name: str | None = None) -> bt.Node:
    """Builds a behavior tree task to close (grasp) with the pinch gripper."""
    return self._build_task(
      {"grasp": eoat_service_pb2.GraspRequest()},
      name or "Close Pinch Gripper",
    )


class IconJawsGripper(GripperInterface):
  """Jaws that are a part of the arm's own ICON module, commanded by width.

  On the real reBot B601-RS the jaws are the seventh motor of the arm's
  actuator chain, which ICON exposes as a `gripper` arm part with one joint per
  finger, each at -width / 2 (zero where they touch). Close moves that part to
  a width through `ai.intrinsic.move_gripper_joints`, which plans in the belief
  world against the gripper object and so keeps its finger joints in step. The
  module bounds the grip itself (its effort limit), so a close to a width inside
  a held part's stops on the part's faces and presses with that limit.

  Open goes through `ai.omts.open_icon_jaws` instead: after a close onto a part
  ICON's setpoint sits inside the width the belief world holds, and an open
  planned from the belief breaks the jaws' velocity limit from ICON's setpoint,
  which ICON refuses (deactivating the module). The skill moves from ICON's
  setpoint and then sets the belief fingers to the sensed width.
  """

  def __init__(
    self,
    solution: Any,
    config: GripperConfig,
    excluded_objects: Sequence[str] = (),
  ) -> None:
    """Initializes the ICON jaws adapter from GripperConfig.

    Args:
        solution: Connected SBL deployment instance.
        config: Scoped GripperConfig of type `'icon_jaws'`.
        excluded_objects: World objects the fingers may touch (the workpiece).
          The skill checks the goal against the world, and a close to a width
          inside the part puts the fingers in it; only these contacts are
          excluded.

    Raises:
        ValueError: If a required `'icon_jaws'` field is missing.
    """
    if (
      config.resource_name is None
      or config.icon_resource_name is None
      or config.gripper_part is None
      or config.open_width_m is None
      or config.close_width_m is None
    ):
      raise ValueError(
        "IconJawsGripper requires resource_name, icon_resource_name, "
        "gripper_part, open_width_m and close_width_m in GripperConfig."
      )
    self._solution = solution
    self._object_name: str = config.resource_name
    self._icon_name: str = config.icon_resource_name
    self._part: str = config.gripper_part
    self._open_width: float = config.open_width_m
    self._close_width: float = config.close_width_m
    self._hold: tuple[float, float] | None = (
      (config.hold_min_width_m, config.hold_max_width_m)
      if config.hold_min_width_m is not None
      and config.hold_max_width_m is not None
      else None
    )
    self._excluded_objects = tuple(excluded_objects)
    self._skill = solution.skills.ai.intrinsic.move_gripper_joints

  @staticmethod
  def finger_goal(width_m: float) -> skills_pb2.VectorNdValue:
    """The two fingers' joint positions for a width between them."""
    return skills_pb2.VectorNdValue(value=[-width_m / 2.0, -width_m / 2.0])

  def build_width_task(self, width_m: float, name: str) -> bt.Node:
    """Builds a task moving the jaws to `width_m` between the fingers."""
    kwargs = {}
    collision_settings = build_exclusion_collision_settings(
      self._solution,
      [(self._object_name, other) for other in self._excluded_objects],
    )
    if collision_settings is not None:
      kwargs["collision_settings"] = collision_settings
    action = self._skill(
      gripper_resource=self._solution.resources[self._icon_name],
      gripper=self._solution.world.get_object(self._object_name),
      gripper_part=self._part,
      goal_position=self.finger_goal(width_m),
      **kwargs,
    )
    return bt.Task(action=action, name=name)

  def build_open_task(self, name: str | None = None) -> bt.Node:
    """Builds a behavior tree task opening the jaws to the open width, from
    ICON's setpoint (`ai.omts.open_icon_jaws`)."""
    # Looked up here, not in __init__: a close alone works on a deployment
    # without the skill.
    action = self._solution.skills.ai.omts.open_icon_jaws(
      icon=self._solution.resources[self._icon_name],
      gripper_part=self._part,
      gripper_object=self._object_name,
      width_m=self._open_width,
    )
    return bt.Task(
      action=action,
      name=name or f"Open Jaws to {self._open_width * 1000:.0f} mm",
    )

  def build_close_task(self, name: str | None = None) -> bt.Node:
    """Builds a behavior tree task closing the jaws to the close width."""
    return self.build_width_task(
      self._close_width,
      name or f"Close Jaws to {self._close_width * 1000:.0f} mm",
    )

  def build_check_hold_task(self, name: str | None = None) -> bt.Node | None:
    """Waits for the jaws to stop and fails unless they stopped on the part
    (`ai.omts.check_icon_jaws`, between `gripper.hold_min_width_m` and
    `hold_max_width_m`); None if the config sets no range. The close
    reports done before the real jaws stop, so this also replaces a wait."""
    if self._hold is None:
      return None
    low, high = self._hold
    action = self._solution.skills.ai.omts.check_icon_jaws(
      icon=self._solution.resources[self._icon_name],
      gripper_part=self._part,
      gripper_object=self._object_name,
      min_width_m=low,
      max_width_m=high,
    )
    return bt.Task(
      action=action,
      name=name
      or f"Check the Jaws Hold the Part ({low * 1000:.1f}-{high * 1000:.1f} mm)",
    )


def build_gripper(
  solution: Any,
  config: GripperConfig,
  excluded_objects: Sequence[str] = (),
) -> GripperInterface:
  """The gripper adapter for `config.type`, the one every entry point uses.

  Args:
      solution: Connected SBL deployment instance.
      config: The cell's gripper configuration.
      excluded_objects: `'icon_jaws'` only: world objects (or
        `'object/entity'`) the fingers may touch when they close, as the part
        held or the door handle's bar; ignored by the other types.

  Returns:
      `DioGripper` (`'dio'`), `PinchGripper` (`'pinch'`), `IconJawsGripper`
      (`'icon_jaws'`), otherwise `RobotiqGripper`.
  """
  if config.type == "dio":
    return DioGripper(solution=solution, config=config)
  if config.type == "pinch":
    return PinchGripper(solution=solution, config=config)
  if config.type == "icon_jaws":
    return IconJawsGripper(
      solution=solution, config=config, excluded_objects=excluded_objects
    )
  return RobotiqGripper(solution=solution, config=config)
