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

"""Unit tests for stateless hardware adapters (Robot, Grippers, DioCncMachine, OrbbecVision)."""

import datetime
import inspect
import types
from unittest import mock

from absl.testing import absltest
from google.protobuf import struct_pb2
from intrinsic.executive.proto import behavior_call_pb2
from intrinsic.hardware.gripper.eoat import eoat_service_pb2
from intrinsic.math.python import data_types
from intrinsic.solutions import behavior_tree as bt
from intrinsic.world.python import object_world_resources

from skills.grasp import plan_cuboid_grasp_pb2
from skills.world import sync_joints_from_icon_pb2
from src.core.config import (
  GripperConfig,
  MachineConfig,
  PoseEstimatorRegistration,
  RobotConfig,
  TargetLimitsConfig,
  VisionConfig,
  load_app_config,
)
from src.core.types import JointPosition
from src.hardware.gripper import (
  DioGripper,
  IconJawsGripper,
  PinchGripper,
  RobotiqGripper,
  build_gripper,
)
from src.hardware.known_pose import KnownPoseVision
from src.hardware.machine import DioCncMachine
from src.hardware.robot import Robot
from src.hardware.vision import OrbbecVision, target_limit_kwargs


class SpeedScaleTest(absltest.TestCase):
  """RobotConfig.speed_scale on every move_robot segment."""

  def _robot(self, scale: float) -> tuple[Robot, mock.MagicMock]:
    solution = mock.MagicMock()
    solution.world.list_object_names.return_value = ["gripper"]
    limits = solution.world.rebot.joint_application_limits
    limits.max_velocity.values = [0.5, 0.5, 0.5, 0.75, 0.75, 0.75]
    limits.max_acceleration.values = [3.0] * 6
    move_robot = solution.skills.ai.intrinsic.move_robot
    move_robot.return_value = bt.PythonScript(function_body="pass")
    robot = Robot(
      solution=solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
        speed_scale=scale,
      ),
    )
    return robot, move_robot.intrinsic_proto.skills.MotionSegment

  def test_every_segment_gets_the_scaled_limits(self):
    robot, segment = self._robot(0.25)
    robot.build_move_joint_task("home")
    robot.build_move_relative_cartesian_task(translation=(0.0, 0.0, -0.06))
    robot.build_move_blended_cartesian_task(
      [("root", "a"), ("root", "b")], motion_type="JOINT"
    )
    self.assertLen(segment.call_args_list, 4)
    for call in segment.call_args_list:
      limits = call.kwargs["joint_limits"]
      self.assertSequenceAlmostEqual(
        limits.max_velocity.values, [0.125] * 3 + [0.1875] * 3
      )
      self.assertSequenceAlmostEqual(limits.max_acceleration.values, [0.75] * 6)
      # positions and jerk stay the arm's own
      self.assertFalse(limits.HasField("max_jerk"))
      self.assertFalse(limits.HasField("min_position"))

  def test_joint_moves_are_straight_unless_asked(self):
    robot, segment = self._robot(1.0)
    motion_type = robot._move_robot_skill.intrinsic_proto.skills.MotionSegment
    robot.build_move_joint_task("home")
    robot.build_move_joint_task("home", motion_type="ANY")
    straight, free = (c.kwargs["motion_type"] for c in segment.call_args_list)
    self.assertEqual(straight, motion_type.MotionType.JOINT)
    self.assertEqual(free, motion_type.MotionType.ANY)

  def test_blended_moves_take_an_offset_per_frame(self):
    robot, segment = self._robot(1.0)
    back = ((0.0, 0.0, -0.03), (0.0, 0.0, 0.0, 1.0))
    robot.build_move_blended_cartesian_task(
      [("root", "g"), ("root", "g")],
      motion_type="JOINT",
      target_frame_offsets=[back, None],
    )
    first, last = (c.kwargs["cartesian_pose"] for c in segment.call_args_list)
    self.assertAlmostEqual(first.target_frame_offset.position.z, -0.03)
    self.assertEqual(first.target_frame_offset.orientation.w, 1.0)
    self.assertFalse(last.HasField("target_frame_offset"))
    with self.assertRaisesRegex(ValueError, "2 target frames"):
      robot.build_move_blended_cartesian_task(
        [("root", "g"), ("root", "g")], target_frame_offsets=[back]
      )
    with self.assertRaisesRegex(ValueError, "not both"):
      robot.build_move_blended_cartesian_task(
        [("root", "g")], target_frame_offset=back, target_frame_offsets=[None]
      )

  def test_scale_one_leaves_the_limits_alone(self):
    robot, segment = self._robot(1.0)
    robot.build_move_joint_task("home")
    self.assertNotIn("joint_limits", segment.call_args.kwargs)
    self.assertIsNone(robot.scaled_joint_limits())

  def test_an_arm_without_application_limits_is_an_error(self):
    robot, _ = self._robot(0.5)
    robot.arm_part.joint_application_limits.max_acceleration.values = []
    with self.assertRaisesRegex(ValueError, "max_acceleration"):
      robot.build_move_joint_task("home")

  def test_the_scale_must_be_in_zero_one(self):
    for scale in (0.0, -0.5, 1.5, float("nan"), "0.5", True):
      with self.subTest(scale=scale):
        with self.assertRaisesRegex(ValueError, "speed_scale"):
          RobotConfig(
            arm_part_name="rebot",
            tool_object_name="gripper",
            tool_frame_name="tool_frame",
            speed_scale=scale,
          )


class GripperFactoryTest(absltest.TestCase):
  """build_gripper: the one adapter factory of every entry point."""

  def test_each_type_gets_its_adapter(self):
    solution = mock.MagicMock()
    real = load_app_config("configs/rebot/app_config_real.yaml").gripper
    sim = load_app_config("configs/rebot/app_config.yaml").gripper
    jaws = build_gripper(solution, real, excluded_objects=("part",))
    self.assertIsInstance(jaws, IconJawsGripper)
    self.assertEqual(jaws._excluded_objects, ("part",))
    self.assertIsInstance(build_gripper(solution, sim), PinchGripper)
    robotiq = load_app_config("configs/omts/app_config.yaml").gripper
    self.assertIsInstance(build_gripper(solution, robotiq), RobotiqGripper)


class HardwareAdaptersTest(absltest.TestCase):
  def test_ur_robot_has_no_disable_collision_checking(self):
    sig = inspect.signature(Robot.__init__)
    self.assertNotIn("disable_collision_checking", sig.parameters)

  def test_ur_robot_motion_and_object_attachment(self):
    mock_solution = mock.MagicMock()
    mock_solution.world.list_object_names.return_value = [
      "gripper",
      "raw_stock_2x3x5",
      "schunk_egp_64nnb",
    ]
    mock_move_robot = mock.MagicMock()
    mock_move_robot.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.move_robot = mock_move_robot
    mock_move_to_contact = mock.MagicMock()
    mock_move_to_contact.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.move_to_contact = mock_move_to_contact
    mock_attach = mock.MagicMock()
    mock_attach.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.attach_object_to_robot = mock_attach
    mock_detach = mock.MagicMock()
    mock_detach.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.detach_object = mock_detach

    robot_config = RobotConfig(
      arm_part_name="ur_module",
      tool_object_name="gripper",
      tool_frame_name="tool_frame",
    )
    robot = Robot(
      solution=mock_solution,
      config=robot_config,
    )

    # Joint move by named configuration
    joint_task = robot.build_move_joint_task("home")
    self.assertIsInstance(joint_task, bt.Task)
    self.assertEqual(joint_task.name, "Move to home")

    # Joint move by JointPosition
    jp_task = robot.build_move_to_joint_position_task(
      JointPosition((0.0, -1.57, 1.57, 0.0, 0.0, 0.0))
    )
    self.assertIsInstance(jp_task, bt.Task)
    # The skill converts only the SDK's JointConfiguration to a JointVec.
    segment_kwargs = (
      mock_move_robot.intrinsic_proto.skills.MotionSegment.call_args.kwargs
    )
    self.assertIsInstance(
      segment_kwargs["joint_position"],
      object_world_resources.JointConfiguration,
    )
    self.assertEqual(
      segment_kwargs["joint_position"].joint_position,
      [0.0, -1.57, 1.57, 0.0, 0.0, 0.0],
    )

    # Cartesian move
    cart_task = robot.build_move_cartesian_task(
      target_frame_name="view",
      target_object_name="root",
      motion_type="ANY",
    )
    self.assertIsInstance(cart_task, bt.Task)
    self.assertEqual(cart_task.name, "Move to root/view (ANY)")
    self.assertNotIn(
      "collision_settings",
      mock_move_robot.intrinsic_proto.skills.MotionSegment.call_args.kwargs,
    )

    # Cartesian move with excluded_collision_pairs
    mock_move_robot.intrinsic_proto.skills.MotionSegment.reset_mock()
    cart_exclude_task = robot.build_move_cartesian_task(
      target_frame_name="pre_place",
      target_object_name="root",
      motion_type="LINEAR",
      excluded_collision_pairs=[("raw_stock_2x3x5", "schunk_egp_64nnb")],
    )
    self.assertIsInstance(cart_exclude_task, bt.Task)
    cart_segment_kwargs = (
      mock_move_robot.intrinsic_proto.skills.MotionSegment.call_args.kwargs
    )
    cart_collision_settings = cart_segment_kwargs["collision_settings"]
    self.assertFalse(cart_collision_settings.disable_collision_checking)
    self.assertLen(cart_collision_settings.collision_rules, 1)
    cart_rule = cart_collision_settings.collision_rules[0]
    self.assertEqual(
      cart_rule.left[0].object.by_name.object_name, "raw_stock_2x3x5"
    )
    self.assertEqual(
      cart_rule.right[0].object.by_name.object_name, "schunk_egp_64nnb"
    )
    self.assertTrue(cart_rule.collision_action.is_excluded)

    # Blended Cartesian move
    mock_move_robot.intrinsic_proto.skills.MotionSegment.reset_mock()
    blended_task = robot.build_move_blended_cartesian_task(
      target_frames=[("root", "transit"), ("root", "machine_approach")],
      motion_type=["ANY", "LINEAR"],
      target_frame_offset=((0.0, 0.0, -0.01), (0.0, 0.0, 0.0, 1.0)),
      excluded_collision_pairs=[("gripper", "raw_stock_2x3x5")],
    )
    self.assertIsInstance(blended_task, bt.Task)
    self.assertIn("ANY/LINEAR", blended_task.name)
    blended_segment_kwargs = (
      mock_move_robot.intrinsic_proto.skills.MotionSegment.call_args.kwargs
    )
    self.assertIn("collision_settings", blended_segment_kwargs)
    self.assertAlmostEqual(
      blended_segment_kwargs["cartesian_pose"].target_frame_offset.position.z,
      -0.01,
    )

    # Relative Cartesian move
    rel_task = robot.build_move_relative_cartesian_task(
      translation=(0.0, 0.0, -0.03), motion_type="LINEAR"
    )
    self.assertIsInstance(rel_task, bt.Task)
    self.assertNotIn(
      "collision_settings",
      mock_move_robot.intrinsic_proto.skills.MotionSegment.call_args.kwargs,
    )

    # Relative Cartesian move with collision exclusion
    mock_move_robot.intrinsic_proto.skills.MotionSegment.reset_mock()
    rel_exclude_task = robot.build_move_relative_cartesian_task(
      translation=(0.0, 0.0, -0.05),
      motion_type="LINEAR",
      excluded_collision_pairs=[("gripper", "raw_stock_2x3x5")],
    )
    self.assertIsInstance(rel_exclude_task, bt.Task)
    segment_kwargs = (
      mock_move_robot.intrinsic_proto.skills.MotionSegment.call_args.kwargs
    )
    collision_settings = segment_kwargs["collision_settings"]
    self.assertFalse(collision_settings.disable_collision_checking)
    self.assertLen(collision_settings.collision_rules, 1)
    rule = collision_settings.collision_rules[0]
    self.assertTrue(rule.collision_action.is_excluded)
    self.assertEqual(
      [ref.object.by_name.object_name for ref in rule.left],
      ["gripper"],
    )
    self.assertEqual(
      [ref.object.by_name.object_name for ref in rule.right],
      ["raw_stock_2x3x5"],
    )

    # Move to contact
    contact_task = robot.build_move_to_contact_task(
      direction=(0.0, 0.0, 1.0),
      contact_force_newtons=15.0,
      timeout_seconds=15.0,
    )
    self.assertIsInstance(contact_task, bt.Task)

    # Attach object to robot
    attach_task = robot.build_attach_object_task("raw_stock_2x3x5")
    self.assertIsInstance(attach_task, bt.Task)
    mock_attach.assert_called_once()
    attach_kwargs = mock_attach.call_args.kwargs
    self.assertEqual(
      attach_kwargs["gripper_entity"].by_name.object_name, "ur_module"
    )
    self.assertEqual(
      attach_kwargs["object_entity"].by_name.object_name, "raw_stock_2x3x5"
    )

    # Detach object from robot
    detach_task = robot.build_detach_object_task("raw_stock_2x3x5")
    self.assertIsInstance(detach_task, bt.Task)
    mock_detach.assert_called_once()
    detach_kwargs = mock_detach.call_args.kwargs
    self.assertEqual(
      detach_kwargs["gripper_entity"].by_name.object_name, "ur_module"
    )
    self.assertEqual(
      detach_kwargs["object_entity"].by_name.object_name, "raw_stock_2x3x5"
    )

  def test_robot_places_object_at_frame(self):
    mock_solution = mock.MagicMock()
    mock_update_world = mock.MagicMock()
    mock_update_world.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.update_world = mock_update_world
    robot = Robot(
      solution=mock_solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
    )

    task = robot.build_place_object_at_frame_task(
      "rebot_printed_part", "part_b_rest"
    )

    self.assertEqual(task.name, "Place rebot_printed_part at root/part_b_rest")
    request = mock_update_world.call_args.kwargs["update"].update_transform
    self.assertEqual(request.node_a.by_name.frame.object_name, "root")
    self.assertEqual(request.node_a.by_name.frame.frame_name, "part_b_rest")
    for node in (request.node_b, request.node_to_update):
      self.assertEqual(node.by_name.object.object_name, "rebot_printed_part")
    self.assertEqual(request.a_t_b.orientation.w, 1.0)
    self.assertEqual(request.a_t_b.position.z, 0.0)

  def test_dio_gripper(self):
    mock_solution = mock.MagicMock()
    dio_set_mock = mock.MagicMock()
    dio_set_mock.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.dio_set_output = dio_set_mock

    gripper_config = GripperConfig(
      type="dio",
      dio_open_pin=0,
      dio_close_pin=1,
      dio_device_name="ur_module",
      dio_output_block_name="standard_out",
    )
    gripper = DioGripper(
      solution=mock_solution,
      config=gripper_config,
    )

    open_task = gripper.build_open_task()
    self.assertEqual(open_task.name, "Open Gripper (DIO)")
    dio_set_mock.assert_called()

    close_task = gripper.build_close_task()
    self.assertEqual(close_task.name, "Close Gripper (DIO)")

  def test_pinch_gripper(self):
    mock_solution = mock.MagicMock()
    control_mock = mock.MagicMock()
    control_mock.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.control_pinch_gripper = control_mock
    gripper_resource = mock.sentinel.gripper_resource
    mock_solution.resources = {"gripper": gripper_resource}

    gripper = PinchGripper(
      solution=mock_solution,
      config=GripperConfig(type="pinch", resource_name="gripper"),
    )

    open_task = gripper.build_open_task()
    self.assertIsInstance(open_task, bt.Sequence)
    self.assertEqual(open_task.name, "Open Pinch Gripper")
    self.assertLen(open_task.children, 2)
    self.assertEqual(
      open_task.children[1].name, "Open Pinch Gripper: settle (1.5 s)"
    )
    control_mock.assert_called_with(
      pinch_gripper=gripper_resource,
      release=eoat_service_pb2.ReleaseRequest(),
    )

    close_task = gripper.build_close_task(name="Grasp")
    self.assertEqual(close_task.name, "Grasp")
    self.assertEqual(close_task.children[1].name, "Grasp: settle (1.5 s)")
    control_mock.assert_called_with(
      pinch_gripper=gripper_resource,
      grasp=eoat_service_pb2.GraspRequest(),
    )

  def test_pinch_gripper_without_settle_dwell(self):
    mock_solution = mock.MagicMock()
    mock_solution.skills.ai.intrinsic.control_pinch_gripper.return_value = (
      bt.PythonScript(function_body="pass")
    )
    mock_solution.resources = {"gripper": mock.sentinel.gripper_resource}

    gripper = PinchGripper(
      solution=mock_solution,
      config=GripperConfig(
        type="pinch", resource_name="gripper", settle_seconds=0.0
      ),
    )

    self.assertIsInstance(gripper.build_close_task(), bt.Task)

  def test_pinch_gripper_requires_resource_name(self):
    with self.assertRaisesRegex(KeyError, "resource_name"):
      GripperConfig(type="pinch")

  def _icon_jaws_config(self, **overrides) -> GripperConfig:
    fields = {
      "type": "icon_jaws",
      "resource_name": "gripper",
      "icon_resource_name": "icon",
      "gripper_part": "gripper",
      "open_width_m": 0.070,
      "close_width_m": 0.036,
    }
    fields.update(overrides)
    return GripperConfig(**fields)

  def test_icon_jaws_gripper(self):
    mock_solution = mock.MagicMock()
    skill_mock = mock.MagicMock()
    skill_mock.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.move_gripper_joints = skill_mock
    open_mock = mock.MagicMock()
    open_mock.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.omts.open_icon_jaws = open_mock
    icon_resource = mock.sentinel.icon_resource
    mock_solution.resources = {"icon": icon_resource}
    jaws_object = mock.sentinel.jaws_object
    mock_solution.world.get_object.return_value = jaws_object

    gripper = IconJawsGripper(
      solution=mock_solution, config=self._icon_jaws_config()
    )

    open_task = gripper.build_open_task()
    self.assertIsInstance(open_task, bt.Task)
    self.assertEqual(open_task.name, "Open Jaws to 70 mm")
    # Open moves from ICON's setpoint, not through the planner.
    skill_mock.assert_not_called()
    open_mock.assert_called_once_with(
      icon=icon_resource,
      gripper_part="gripper",
      gripper_object="gripper",
      width_m=0.070,
    )

    close_task = gripper.build_close_task(name="Grasp")
    self.assertEqual(close_task.name, "Grasp")
    mock_solution.world.get_object.assert_called_with("gripper")
    kwargs = skill_mock.call_args.kwargs
    self.assertIs(kwargs["gripper_resource"], icon_resource)
    self.assertIs(kwargs["gripper"], jaws_object)
    self.assertEqual(kwargs["gripper_part"], "gripper")
    # Each finger at -width / 2, zero where they touch.
    self.assertSequenceAlmostEqual(
      skill_mock.call_args.kwargs["goal_position"].value, [-0.018, -0.018]
    )
    # No objects to exclude: the skill checks every collision.
    self.assertNotIn("collision_settings", skill_mock.call_args.kwargs)

  def test_icon_jaws_gripper_checks_the_hold_when_it_has_a_range(self):
    mock_solution = mock.MagicMock()
    check = mock_solution.skills.ai.omts.check_icon_jaws
    check.return_value = bt.PythonScript(function_body="pass")
    mock_solution.resources = {"icon": mock.sentinel.icon_resource}
    plain = IconJawsGripper(
      solution=mock_solution, config=self._icon_jaws_config()
    )
    self.assertIsNone(plain.build_check_hold_task())
    check.assert_not_called()

    gripper = IconJawsGripper(
      solution=mock_solution,
      config=self._icon_jaws_config(
        hold_min_width_m=0.0375, hold_max_width_m=0.042
      ),
    )
    task = gripper.build_check_hold_task()
    self.assertIsInstance(task, bt.Task)
    self.assertEqual(task.name, "Check the Jaws Hold the Part (37.5-42.0 mm)")
    check.assert_called_once_with(
      icon=mock.sentinel.icon_resource,
      gripper_part="gripper",
      gripper_object="gripper",
      min_width_m=0.0375,
      max_width_m=0.042,
    )
    # The other grippers cannot tell.
    self.assertIsNone(
      DioGripper(
        solution=mock.MagicMock(),
        config=GripperConfig(
          type="dio",
          dio_open_pin=0,
          dio_close_pin=1,
          dio_output_block_name="digital_out",
          dio_device_name="ur_module",
        ),
      ).build_check_hold_task()
    )

  def test_icon_jaws_hold_range_checks(self):
    for low, high in ((0.035, 0.042), (0.040, 0.039), (0.0375, 0.070)):
      with self.subTest(low=low, high=high):
        with self.assertRaisesRegex(ValueError, "hold_min_width_m"):
          self._icon_jaws_config(hold_min_width_m=low, hold_max_width_m=high)
    with self.assertRaisesRegex(ValueError, "go together"):
      self._icon_jaws_config(hold_min_width_m=0.0375)

  def test_icon_jaws_gripper_excludes_the_part(self):
    mock_solution = mock.MagicMock()
    mock_solution.world.list_object_names.return_value = [
      "gripper",
      "rebot_printed_part",
    ]
    skill_mock = mock_solution.skills.ai.intrinsic.move_gripper_joints
    skill_mock.return_value = bt.PythonScript(function_body="pass")
    gripper = IconJawsGripper(
      solution=mock_solution,
      config=self._icon_jaws_config(),
      excluded_objects=("rebot_printed_part", "not_in_the_world"),
    )

    gripper.build_close_task()

    settings = skill_mock.call_args.kwargs["collision_settings"]
    self.assertFalse(settings.disable_collision_checking)
    self.assertLen(settings.collision_rules, 1)
    rule = settings.collision_rules[0]
    self.assertTrue(rule.collision_action.is_excluded)
    self.assertEqual(rule.left[0].object.by_name.object_name, "gripper")
    self.assertEqual(
      rule.right[0].object.by_name.object_name, "rebot_printed_part"
    )

  def test_icon_jaws_gripper_config_checks(self):
    with self.assertRaisesRegex(KeyError, "close_width_m"):
      GripperConfig(
        type="icon_jaws",
        resource_name="gripper",
        icon_resource_name="icon",
        gripper_part="gripper",
        open_width_m=0.07,
      )
    with self.assertRaisesRegex(ValueError, "close_width_m < open_width_m"):
      self._icon_jaws_config(open_width_m=0.03, close_width_m=0.036)
    with self.assertRaisesRegex(ValueError, "close_width_m < open_width_m"):
      self._icon_jaws_config(close_width_m=-0.001)

  def test_robotiq_gripper_explicit_params(self):
    mock_solution = mock.MagicMock()
    gripper_cmd_mock = mock.MagicMock()
    gripper_cmd_mock.return_value = bt.PythonScript(function_body="pass")
    mock_joint_state_cls = mock.MagicMock()
    gripper_cmd_mock.ai.intrinsic.JointState = mock_joint_state_cls
    mock_solution.skills.ai.intrinsic.gripper_cmd_skill = gripper_cmd_mock

    gripper_config = GripperConfig(
      type="robotiq",
      joint_name="robotiq_hande_left_finger_joint",
      open_position=0.025,
      close_position=0.0,
    )
    gripper = RobotiqGripper(
      solution=mock_solution,
      config=gripper_config,
    )

    open_task = gripper.build_open_task()
    self.assertEqual(open_task.name, "Open Robotiq Gripper")
    mock_joint_state_cls.assert_called_with(
      name=["robotiq_hande_left_finger_joint"],
      position=[0.025],
    )

    close_task = gripper.build_close_task()
    self.assertEqual(close_task.name, "Close Robotiq Gripper")
    mock_joint_state_cls.assert_called_with(
      name=["robotiq_hande_left_finger_joint"],
      position=[0.0],
    )

  def test_robotiq_gripper_custom_params(self):
    mock_solution = mock.MagicMock()
    gripper_cmd_mock = mock.MagicMock()
    gripper_cmd_mock.return_value = bt.PythonScript(function_body="pass")
    mock_joint_state_cls = mock.MagicMock()
    gripper_cmd_mock.ai.intrinsic.JointState = mock_joint_state_cls
    mock_solution.skills.ai.intrinsic.gripper_cmd_skill = gripper_cmd_mock

    gripper_config = GripperConfig(
      type="robotiq",
      joint_name="custom_finger_joint",
      open_position=0.005,
      close_position=0.020,
      action_name="/custom/action",
    )
    gripper = RobotiqGripper(
      solution=mock_solution,
      config=gripper_config,
    )

    open_task = gripper.build_open_task(name="Custom Open")
    self.assertEqual(open_task.name, "Custom Open")
    mock_joint_state_cls.assert_called_with(
      name=["custom_finger_joint"],
      position=[0.005],
    )
    gripper_cmd_mock.assert_called_with(
      command=mock_joint_state_cls.return_value,
      action_name="/custom/action",
    )

  def test_robot_ignore_is_settled(self):
    mock_solution = mock.MagicMock()
    mock_move_robot = mock_solution.skills.ai.intrinsic.move_robot
    mock_move_robot.return_value = bt.PythonScript(function_body="pass")

    # Default: move_robot waits for ICON's settled check.
    Robot(
      solution=mock_solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
    ).build_move_joint_task("home")
    self.assertNotIn("execution_parameters", mock_move_robot.call_args.kwargs)

    # The real reBot: each move ends with its trajectory.
    robot = Robot(
      solution=mock_solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
        ignore_is_settled=True,
      ),
    )
    params = mock_move_robot.intrinsic_proto.skills.ExecutionParameters
    for task in (
      robot.build_move_joint_task("home"),
      robot.build_move_joint_task([0.1, 0.0, 0.0, 0.0, 0.0, 0.0]),
    ):
      self.assertIsInstance(task, bt.Task)
      params.assert_called_with(ignore_is_settled_condition=True)
      self.assertIs(
        mock_move_robot.call_args.kwargs["execution_parameters"],
        params.return_value,
      )

  def test_known_pose_vision_feeds_the_belief_pose_to_the_grasp_skill(self):
    mock_solution = mock.MagicMock()
    root_t_part = data_types.Pose3(translation=[0.56, 0.0, 0.1584])
    mock_solution.world.get_transform.return_value = root_t_part
    plan = mock_solution.skills.ai.omts.plan_cuboid_grasp
    plan.return_value = bt.PythonScript(function_body="pass")
    vision = KnownPoseVision(
      solution=mock_solution,
      config=load_app_config("configs/rebot/app_config_real.yaml").vision,
    )

    task = vision.build_perception_and_spawn_task(
      approach_offset_z=0.06,
      parent_object="root",
      pregrasp_frame_name="pre_grasp",
      grasp_frame_name="grasp",
      tool_object_name="gripper",
      tool_frame_name="tool_frame",
      approach_tilt_degrees=75.0,
      yaw_symmetry_degrees=90.0,
    )

    self.assertIsInstance(task, bt.Task)
    self.assertEqual(task.name, "Known-Pose Grasp Frame Update")
    mock_solution.world.get_object.assert_called_with(
      "ai.intrinsic.rebot_printed_part"
    )
    kwargs = plan.call_args.kwargs
    # Naming the parent as the camera makes the pose the part's pose in it.
    self.assertEqual(kwargs["camera_name"], "root")
    self.assertAlmostEqual(kwargs["camera_t_target"].position.x, 0.56)
    self.assertAlmostEqual(kwargs["camera_t_target"].position.z, 0.1584)
    self.assertEqual(kwargs["approach_tilt_degrees"], 75.0)
    self.assertEqual(kwargs["min_safe_z"], 0.13)
    with self.assertRaises(ValueError):
      vision.build_capture_image_task()

  def test_dio_cnc_machine_with_world_joint_sync(self):
    mock_solution = mock.MagicMock()
    mock_solution.skills.ai.intrinsic.dio_set_output.return_value = (
      bt.PythonScript(function_body="pass")
    )
    mock_dio_read = mock.MagicMock()
    mock_dio_read.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.dio_read_input = mock_dio_read
    mock_solution.skills.ai.intrinsic.dio_wait_for_input = None
    mock_update_world = mock.MagicMock()
    mock_update_world.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.update_world = mock_update_world

    machine_config = MachineConfig(
      door_open_pin=2,
      door_close_pin=3,
      vise_open_pin=4,
      vise_close_pin=5,
      cycle_start_pin=6,
      cycle_complete_input_pin=0,
      device_name="ur_module",
      enclosure_object_name="cnc_enclosure",
      vise_object_name="schunk_egp_64nnb",
      door_open_joints=(0.4,),
      door_closed_joints=(0.0,),
      vise_open_joints=(0.01, 0.01),
      vise_closed_joints=(0.0, 0.0),
      output_block_name="standard_out",
      input_block_name="standard_in",
    )
    machine = DioCncMachine(
      solution=mock_solution,
      config=machine_config,
    )

    open_door_task = machine.build_open_door_task()
    self.assertIsInstance(open_door_task, bt.Sequence)
    self.assertEqual(len(open_door_task.children), 3)
    self.assertEqual(
      open_door_task.children[1].name, "Wait for CNC Door Open (10.0s)"
    )
    mock_update_world.assert_called()

    close_door_task = machine.build_close_door_task()
    self.assertIsInstance(close_door_task, bt.Sequence)
    self.assertEqual(len(close_door_task.children), 3)
    self.assertEqual(
      close_door_task.children[1].name, "Wait for CNC Door Closed (10.0s)"
    )

    close_vise_task = machine.build_close_vise_task()
    self.assertIsInstance(close_vise_task, bt.Sequence)
    self.assertEqual(len(close_vise_task.children), 2)

    trigger_task = machine.build_trigger_cycle_task()
    self.assertIsInstance(trigger_task, bt.Sequence)
    self.assertEqual(len(trigger_task.children), 3)

    wait_task = machine.build_wait_cycle_complete_task(timeout_seconds=12.5)
    self.assertIsInstance(wait_task, bt.Sequence)
    self.assertEqual(len(wait_task.children), 2)
    mock_dio_read.assert_called_once_with(
      block_name="standard_in", adio=mock_solution.resources["ur_module"]
    )

    # Verify fallback to timed dwell when cycle_complete_input_pin is None
    no_pin_config = MachineConfig(
      door_open_pin=2,
      door_close_pin=3,
      vise_open_pin=4,
      vise_close_pin=5,
      cycle_start_pin=6,
      cycle_complete_input_pin=None,
      device_name="ur_module",
      enclosure_object_name=None,
      vise_object_name=None,
      door_open_joints=(0.4,),
      door_closed_joints=(0.0,),
      vise_open_joints=(0.01, 0.01),
      vise_closed_joints=(0.0, 0.0),
      output_block_name="standard_out",
      input_block_name="standard_in",
    )
    machine_no_pin = DioCncMachine(
      solution=mock_solution,
      config=no_pin_config,
    )
    dwell_only_task = machine_no_pin.build_wait_cycle_complete_task(
      timeout_seconds=10.0
    )
    self.assertIsInstance(dwell_only_task, bt.Task)

  def test_dio_cnc_machine_skips_update_world_when_object_missing_in_world(
    self,
  ):
    mock_solution = mock.MagicMock()
    mock_solution.world.list_object_names.return_value = [
      "root",
      "ur_module",
      "gripper",
      "raw_stock_2x3x5",
    ]
    mock_solution.skills.ai.intrinsic.dio_set_output.return_value = (
      bt.PythonScript(function_body="pass")
    )
    mock_update_world = mock.MagicMock()
    mock_update_world.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.update_world = mock_update_world

    machine_config = MachineConfig(
      door_open_pin=2,
      door_close_pin=3,
      vise_open_pin=4,
      vise_close_pin=5,
      cycle_start_pin=6,
      cycle_complete_input_pin=None,
      device_name="ur_module",
      enclosure_object_name="cnc_enclosure",
      vise_object_name="schunk_egp_64nnb",
      door_open_joints=(0.4,),
      door_closed_joints=(0.0,),
      vise_open_joints=(0.01, 0.01),
      vise_closed_joints=(0.0, 0.0),
      output_block_name="standard_out",
      input_block_name="standard_in",
    )
    machine = DioCncMachine(
      solution=mock_solution,
      config=machine_config,
    )

    open_door_task = machine.build_open_door_task()
    self.assertIsInstance(open_door_task, bt.Sequence)
    self.assertEqual(len(open_door_task.children), 2)
    self.assertEqual(
      open_door_task.children[1].name, "Wait for CNC Door Open (10.0s)"
    )
    mock_update_world.assert_not_called()

    open_vise_task = machine.build_open_vise_task()
    self.assertIsInstance(open_vise_task, bt.Task)
    mock_update_world.assert_not_called()

  def test_ur_robot_skips_collision_rules_for_missing_world_objects(self):
    mock_solution = mock.MagicMock()
    mock_solution.world.list_object_names.return_value = [
      "root",
      "ur_module",
      "gripper",
      "raw_stock_2x3x5",
    ]
    mock_move_robot = mock.MagicMock()
    mock_move_robot.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.move_robot = mock_move_robot

    robot = Robot(
      solution=mock_solution,
      config=RobotConfig(
        arm_part_name="ur_module",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
    )

    cart_task = robot.build_move_cartesian_task(
      target_frame_name="machine_approach",
      target_object_name="root",
      motion_type="ANY",
      excluded_collision_pairs=[
        ("raw_stock_2x3x5", "schunk_egp_64nnb"),
        ("gripper", "schunk_egp_64nnb"),
        ("gripper", "raw_stock_2x3x5"),
      ],
    )
    self.assertIsInstance(cart_task, bt.Task)
    cart_segment_kwargs = (
      mock_move_robot.intrinsic_proto.skills.MotionSegment.call_args.kwargs
    )
    cart_collision_settings = cart_segment_kwargs["collision_settings"]
    self.assertFalse(cart_collision_settings.disable_collision_checking)
    self.assertLen(cart_collision_settings.collision_rules, 1)
    cart_rule = cart_collision_settings.collision_rules[0]
    self.assertEqual(cart_rule.left[0].object.by_name.object_name, "gripper")
    self.assertEqual(
      cart_rule.right[0].object.by_name.object_name, "raw_stock_2x3x5"
    )

  def test_a_collision_pair_can_name_one_entity_of_an_object(self):
    mock_solution = mock.MagicMock()
    mock_solution.world.list_object_names.return_value = [
      "root",
      "rebot",
      "printer",
      "part",
    ]
    mock_solution.world.get_object.return_value.proto.entities = {
      "e0": types.SimpleNamespace(name="heatbed_link")
    }
    mock_move_robot = mock.MagicMock()
    mock_move_robot.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.move_robot = mock_move_robot
    robot = Robot(
      solution=mock_solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
    )

    robot.build_move_cartesian_task(
      target_frame_name="view",
      target_object_name="root",
      motion_type="ANY",
      excluded_collision_pairs=[("printer/heatbed_link", "part")],
    )

    settings = (
      mock_move_robot.intrinsic_proto.skills.MotionSegment.call_args.kwargs[
        "collision_settings"
      ]
    )
    self.assertLen(settings.collision_rules, 1)
    rule = settings.collision_rules[0]
    left = rule.left[0].object_with_filter
    self.assertEqual(left.reference.by_name.object_name, "printer")
    self.assertEqual(list(left.entity_filter.entity_names), ["heatbed_link"])
    self.assertEqual(rule.right[0].object.by_name.object_name, "part")

  def test_real_perception_pick_runs_on_skills_from_the_d415(self):
    """The real arm's perception step: the D415's colour and depth, the
    cube's estimator, and the grasp skill told the camera, so the skill puts
    the camera-frame estimate in root (estimate_box's host-side fix in 7e).
    Nothing on the way through is a PythonScript, which needs the
    code-execution pod (it restarted twice in 7e); only the dwell between
    tries is."""
    config = load_app_config(
      "configs/rebot/app_config_real_perception.yaml"
    ).vision
    mock_solution = mock.MagicMock()
    camera = mock.MagicMock(types=["CameraConfig"])
    perception = mock.MagicMock(
      types=["intrinsic_proto.perception.v1.PoseEstimationService"]
    )
    mock_solution.resources = {
      "realsense_camera": camera,
      "nvidia_pose_estimator_service": perception,
      "train_service": mock.MagicMock(),
    }
    for skill in ("capture_images", "estimate_pose_multi_view"):
      action = mock.MagicMock(spec=bt.ActionBase)
      action.proto = mock.MagicMock()
      getattr(mock_solution.skills.ai.intrinsic, skill).return_value = action
    plan = mock.MagicMock(spec=bt.ActionBase)
    plan.proto = mock.MagicMock()
    mock_solution.skills.ai.omts.plan_cuboid_grasp.return_value = plan
    register = mock.MagicMock(spec=bt.ActionBase)
    register.proto = mock.MagicMock()
    mock_solution.skills.ai.omts.register_pose_estimator.return_value = register

    vision = OrbbecVision(solution=mock_solution, config=config)
    node = vision.build_perception_and_spawn_task(
      approach_offset_z=0.06,
      parent_object="root",
      pregrasp_frame_name="pre_grasp",
      grasp_frame_name="grasp",
      tool_object_name="gripper",
      tool_frame_name="tool_frame",
      approach_tilt_degrees=55.0,
      yaw_symmetry_degrees=90.0,
    )

    self.assertIsInstance(node, bt.Retry)
    for task in node.child.children:
      # A PythonScript is kept as the task's code execution, a skill call is
      # not (the mocked skill actions have no proto to inspect instead).
      self.assertIsNone(task._code_execution, task.name)  # pylint: disable=protected-access
    capture = mock_solution.skills.ai.intrinsic.capture_images.call_args
    self.assertIs(capture.kwargs["camera"], camera)
    self.assertEqual(list(capture.kwargs["sensor_ids"]), [1, 2])
    estimate = mock_solution.skills.ai.intrinsic.estimate_pose_multi_view
    self.assertEqual(
      estimate.call_args.kwargs["pose_estimator"].id,
      "test_cuboid_40x40x40_cube_estimator",
    )
    self.assertEqual(
      estimate.call_args.kwargs["pose_estimator"].package, "ai.omts"
    )
    # A hung estimate fails after the config's timeout, into the retry
    # (step 5); the SDK's actions carry it in their call's proto.
    self.assertEqual(
      estimate.return_value.execute_timeout, datetime.timedelta(seconds=60)
    )
    self.assertIsInstance(bt.ActionBase.execute_timeout, property)
    kwargs = mock_solution.skills.ai.omts.plan_cuboid_grasp.call_args.kwargs
    # Every parameter the adapter passes is one the skill has.
    fields = set(
      plan_cuboid_grasp_pb2.PlanCuboidGraspParams.DESCRIPTOR.fields_by_name
    )
    self.assertEmpty(set(kwargs) - fields)
    # The target limits, as the skill's messages (step 2).
    self.assertAlmostEqual(kwargs["workspace_min"].x, 0.25)
    self.assertAlmostEqual(kwargs["workspace_max"].z, 0.20)
    self.assertEqual(kwargs["max_reach_m"], 0.55)
    self.assertEqual(kwargs["reach_origin_object"], "rebot")
    self.assertEqual(kwargs["max_tilt_degrees"], 10.0)
    # Unset limits are not passed, so they stay off in the skill.
    self.assertEqual(target_limit_kwargs(None), {})
    self.assertEqual(
      target_limit_kwargs(TargetLimitsConfig(max_reach_m=0.5)),
      {"max_reach_m": 0.5},
    )
    self.assertEqual(kwargs["camera_name"], "realsense_camera")
    self.assertEqual(kwargs["min_safe_z"], 0.09)
    self.assertEqual(kwargs["approach_tilt_degrees"], 55.0)
    registration = vision.build_registration_task()
    self.assertIsNotNone(registration)
    self.assertEqual(
      mock_solution.skills.ai.omts.register_pose_estimator.call_args.kwargs[
        "text_prompt"
      ],
      "black cube",
    )

  def test_orbbec_vision_atomic_retryable_perception(self):
    mock_solution = mock.MagicMock()
    mock_camera_resource = mock.MagicMock()
    mock_camera_resource.types = ["CameraConfig"]
    mock_perception_resource = mock.MagicMock()
    mock_perception_resource.types = [
      "intrinsic_proto.perception.v1.PoseEstimationService"
    ]
    mock_solution.resources = {
      "orbbec_camera": mock_camera_resource,
      "nvidia_pose_estimator_service": mock_perception_resource,
    }
    mock_capture_action = mock.MagicMock(spec=bt.ActionBase)
    mock_capture_action.proto = mock.MagicMock()
    mock_solution.skills.ai.intrinsic.capture_images.return_value = (
      mock_capture_action
    )
    mock_estimate_action = mock.MagicMock(spec=bt.ActionBase)
    mock_estimate_action.proto = mock.MagicMock()
    mock_solution.skills.ai.intrinsic.estimate_pose_multi_view.return_value = (
      mock_estimate_action
    )
    vision_config = VisionConfig(
      camera_name="orbbec_camera",
      perception_service_name="nvidia_pose_estimator_service",
      pose_estimator_id="ai.intrinsic.raw_stock_2x3x5_estimator_text",
      scene_object_id="ai.intrinsic.raw_stock_2x3x5",
      sensor_ids=(1, 4),
      min_num_instances=1,
      infeed_mode="perception",
      min_safe_z=0.95,
    )
    vision = OrbbecVision(
      solution=mock_solution,
      config=vision_config,
    )
    task = vision.build_perception_and_spawn_task(
      approach_offset_z=0.08,
      parent_object="root",
      pregrasp_frame_name="pre_grasp",
      grasp_frame_name="grasp",
      tool_object_name="gripper",
      tool_frame_name="tool_frame",
      max_tries=3,
    )
    self.assertIsInstance(task, bt.Retry)
    inner_seq = task.child
    self.assertIsInstance(inner_seq, bt.Sequence)
    self.assertEqual(len(inner_seq.children), 3)
    self.assertEqual(inner_seq.children[0].name, "1. Capture RGB-D Images")
    self.assertEqual(
      inner_seq.children[1].name, "2. Estimate 6D Workpiece Poses"
    )
    self.assertEqual(
      inner_seq.children[2].name,
      "3. Calculate & Update Dynamic Grasp & Pre-Grasp Frames",
    )

    # With an external grasp planner, step 3 only localizes the workpiece.
    suppressed = vision.build_perception_and_spawn_task(
      approach_offset_z=0.08,
      parent_object="root",
      pregrasp_frame_name="pre_grasp",
      grasp_frame_name="grasp",
      tool_object_name="gripper",
      tool_frame_name="tool_frame",
      publish_grasp_frames=False,
      max_tries=3,
    )
    self.assertEqual(
      suppressed.child.children[2].name, "3. Update Detected Workpiece Pose"
    )

  def test_orbbec_vision_registers_the_estimator_before_perception(self):
    mock_solution = mock.MagicMock()
    mock_camera = mock.MagicMock()
    mock_camera.types = ["CameraConfig"]
    mock_perception = mock.MagicMock()
    mock_perception.types = [
      "intrinsic_proto.perception.v1.PoseEstimationService"
    ]
    mock_train = mock.MagicMock()
    mock_solution.resources = {
      "orbbec_camera": mock_camera,
      "nvidia_pose_estimator_service": mock_perception,
      "train_service": mock_train,
    }
    register_action = mock.MagicMock(spec=bt.ActionBase)
    register_action.proto = mock.MagicMock()
    register = mock_solution.skills.ai.omts.register_pose_estimator
    register.return_value = register_action
    for skill in ("capture_images", "estimate_pose_multi_view"):
      action = mock.MagicMock(spec=bt.ActionBase)
      action.proto = mock.MagicMock()
      getattr(mock_solution.skills.ai.intrinsic, skill).return_value = action
    config = VisionConfig(
      camera_name="orbbec_camera",
      perception_service_name="nvidia_pose_estimator_service",
      pose_estimator_id="ai.intrinsic.part_on_table_025",
      scene_object_id="ai.intrinsic.part",
      sensor_ids=(1, 4),
      min_num_instances=1,
      infeed_mode="perception",
      min_safe_z=0.13,
      registration=PoseEstimatorRegistration(confidence_threshold=0.3),
    )
    vision = OrbbecVision(solution=mock_solution, config=config)
    node = vision.build_perception_and_spawn_task(
      approach_offset_z=0.06,
      parent_object="root",
      pregrasp_frame_name="pre_grasp",
      grasp_frame_name="grasp",
      tool_object_name="gripper",
      tool_frame_name="tool_frame",
    )
    # The perception step does not register: the tree does that once, before
    # the arm moves (`build_registration_task`).
    self.assertIsInstance(node, bt.Retry)
    register.assert_not_called()
    registration = vision.build_registration_task()
    self.assertEqual(registration.name, "0. Register Pose Estimator")
    kwargs = register.call_args.kwargs
    self.assertEqual(kwargs["scene_object"].package, "ai.intrinsic")
    self.assertEqual(kwargs["scene_object"].name, "part")
    self.assertEqual(kwargs["pose_estimator"].name, "part_on_table_025")
    self.assertEqual(kwargs["installed_assets"].name, "intrinsic_runtime")
    self.assertIs(kwargs["train_service"], mock_train)
    self.assertEqual(kwargs["confidence_threshold"], 0.3)
    self.assertEqual(kwargs["text_prompt"], "object on a table")

    # Without registration there is no task, and the node is the same pipeline.
    plain = OrbbecVision(
      solution=mock_solution,
      config=VisionConfig(**{**config.__dict__, "registration": None}),
    )
    self.assertIsNone(plain.build_registration_task())
    self.assertIsInstance(
      plain.build_perception_and_spawn_task(
        approach_offset_z=0.06,
        parent_object="root",
        pregrasp_frame_name="pre_grasp",
        grasp_frame_name="grasp",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
      bt.Retry,
    )

  def test_orbbec_vision_can_plan_the_grasp_with_the_skill(self):
    mock_solution = mock.MagicMock()
    mock_camera = mock.MagicMock()
    mock_camera.types = ["CameraConfig"]
    mock_perception = mock.MagicMock()
    mock_perception.types = [
      "intrinsic_proto.perception.v1.PoseEstimationService"
    ]
    mock_solution.resources = {
      "orbbec_camera": mock_camera,
      "nvidia_pose_estimator_service": mock_perception,
    }
    for skill in ("capture_images", "estimate_pose_multi_view"):
      action = mock.MagicMock(spec=bt.ActionBase)
      action.proto = mock.MagicMock()
      getattr(mock_solution.skills.ai.intrinsic, skill).return_value = action
    plan = mock_solution.skills.ai.omts.plan_cuboid_grasp
    plan_action = mock.MagicMock(spec=bt.ActionBase)
    plan_action.proto = mock.MagicMock()
    plan.return_value = plan_action

    def vision(**overrides):
      return OrbbecVision(
        solution=mock_solution,
        config=VisionConfig(
          camera_name="orbbec_camera",
          perception_service_name="nvidia_pose_estimator_service",
          pose_estimator_id="ai.intrinsic.part_on_table_025",
          scene_object_id="ai.intrinsic.part",
          sensor_ids=(1, 4),
          min_num_instances=1,
          infeed_mode="perception",
          min_safe_z=0.13,
          **overrides,
        ),
      )

    def perception(v, **kwargs):
      return v.build_perception_and_spawn_task(
        approach_offset_z=0.06,
        parent_object="root",
        pregrasp_frame_name="pre_grasp",
        grasp_frame_name="grasp",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
        approach_tilt_degrees=75.0,
        yaw_symmetry_degrees=90.0,
        **kwargs,
      )

    node = perception(vision(frame_calculator="skill"))
    # The same node name as the script's, in the same place.
    self.assertEqual(
      node.child.children[2].name,
      "3. Calculate & Update Dynamic Grasp & Pre-Grasp Frames",
    )
    kwargs = plan.call_args.kwargs
    self.assertEqual(kwargs["camera_name"], "orbbec_camera")
    self.assertEqual(kwargs["target_scene_object_id"], "ai.intrinsic.part")
    self.assertEqual(kwargs["min_safe_z"], 0.13)
    self.assertEqual(kwargs["approach_tilt_degrees"], 75.0)
    self.assertEqual(kwargs["yaw_symmetry_degrees"], 90.0)
    self.assertTrue(kwargs["publish_grasp_frames"])
    suppressed = perception(
      vision(frame_calculator="skill"), publish_grasp_frames=False
    )
    self.assertEqual(
      suppressed.child.children[2].name, "3. Update Detected Workpiece Pose"
    )

    # The script stays the default, and the skill is not called for it.
    plan.reset_mock()
    perception(vision())
    plan.assert_not_called()

    with self.assertRaisesRegex(ValueError, "frame_calculator"):
      vision(frame_calculator="magic")

  def test_orbbec_vision_signature_cleanups(self):
    sig = inspect.signature(OrbbecVision.build_perception_and_spawn_task)
    self.assertNotIn("target_scene_object_id", sig.parameters)
    self.assertNotIn("pose_estimator_id", sig.parameters)
    self.assertNotIn("min_num_instances", sig.parameters)
    self.assertNotIn("min_safe_z", sig.parameters)
    self.assertIn("tool_object_name", sig.parameters)
    self.assertIn("tool_frame_name", sig.parameters)

  def test_dynamic_frame_calculator_min_safe_z_and_camera_validation(self):
    from src.utils.dynamic_frame_calculator import (
      calculate_and_update_dynamic_frames,
    )

    mock_context = mock.MagicMock()
    mock_context.object_world = mock.MagicMock()
    mock_context.object_world.get_transform.return_value = None

    params = mock.MagicMock()
    params.parent_object = "root"
    params.camera_name = "orbbec_camera"
    params.pos_x = 0.3
    params.pos_y = -0.2
    params.pos_z = 0.6657
    params.ori_x = 0.0
    params.ori_y = 0.0
    params.ori_z = 0.0
    params.ori_w = 1.0
    params.approach_offset_z = 0.08
    params.pregrasp_frame_name = "pre_grasp"
    params.grasp_frame_name = "grasp"
    params.target_scene_object_id = "ai.intrinsic.raw_stock_2x3x5"
    params.tool_object_name = "gripper"
    params.tool_frame_name = "tool_frame"

    # OMTS threshold (0.95m) rejects 0.6657m
    params.min_safe_z = 0.95
    with self.assertRaisesRegex(
      ValueError, r"Calculated workpiece target Z \(0\.6657m\) is below"
    ):
      calculate_and_update_dynamic_frames(mock_context, params)

    # Lab BB-01 threshold (0.60m) accepts 0.6657m
    params.min_safe_z = 0.60
    calculate_and_update_dynamic_frames(mock_context, params)

    # Missing camera object raises ValueError directly
    mock_context.object_world.orbbec_camera = None
    with self.assertRaisesRegex(
      ValueError, r"Camera object 'orbbec_camera' not found in world\."
    ):
      calculate_and_update_dynamic_frames(mock_context, params)

  def test_resolve_adio_resource_with_strict_resources_container(self):
    from src.utils.math_utils import resolve_adio_resource

    class _FakeResourceHandle:
      def __init__(self, types: list[str]) -> None:
        self.types = types

    class _StrictResources:
      def __init__(self, items: dict[str, object]) -> None:
        self._resources = items

      def __getitem__(self, name: str) -> object:
        return self._resources[name]

      def __getattr__(self, name: str) -> object:
        return self._resources[name]

    fake_ur_handle = _FakeResourceHandle(
      ["intrinsic_proto.world.RobotCalibrationDataService"]
    )
    fake_adio_handle = _FakeResourceHandle(["Icon2AdioPart"])
    strict_resources = _StrictResources(
      {
        "ur_module": fake_ur_handle,
        "adio_device": fake_adio_handle,
      }
    )
    mock_solution = mock.MagicMock()
    mock_solution.resources = strict_resources

    # Note: hasattr(strict_resources, "__contains__") raises KeyError!
    with self.assertRaises(KeyError):
      hasattr(strict_resources, "__contains__")

    # Non-ADIO resource handle (RobotCalibrationDataService) must return None
    self.assertIsNone(resolve_adio_resource(mock_solution, "ur_module"))
    # ADIO-capable resource handle (Icon2AdioPart) is returned
    self.assertIs(
      resolve_adio_resource(mock_solution, "adio_device"),
      fake_adio_handle,
    )
    self.assertIsNone(resolve_adio_resource(mock_solution, "missing_device"))

  def _door_robot(self, *entities: str) -> tuple[Robot, mock.MagicMock]:
    """A reBot-like Robot whose world has a printer with `entities`."""
    mock_solution = mock.MagicMock()
    mock_solution.world.list_object_names.return_value = ["gripper", "printer"]
    mock_solution.world.get_object.return_value.proto.entities = {
      f"e{i}": types.SimpleNamespace(name=name)
      for i, name in enumerate(entities)
    }
    move_robot = mock.MagicMock()
    move_robot.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.move_robot = move_robot
    robot = Robot(
      solution=mock_solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
    )
    return robot, move_robot

  def test_joint_move_carries_its_collision_exclusions(self):
    robot, move_robot = self._door_robot("crank_handle")
    robot.build_move_joint_task(
      [0.0] * 6, excluded_collision_pairs=[("gripper", "printer/crank_handle")]
    )
    kwargs = move_robot.intrinsic_proto.skills.MotionSegment.call_args.kwargs
    (rule,) = kwargs["collision_settings"].collision_rules
    self.assertEqual(rule.left[0].object.by_name.object_name, "gripper")
    self.assertEqual(
      list(rule.right[0].object_with_filter.entity_filter.entity_names),
      ["crank_handle"],
    )
    move_robot.intrinsic_proto.skills.MotionSegment.reset_mock()
    robot.build_move_joint_task([0.0] * 6)
    self.assertNotIn(
      "collision_settings",
      move_robot.intrinsic_proto.skills.MotionSegment.call_args.kwargs,
    )

  def test_entity_exclusion_names_only_that_entity(self):
    robot, move_robot = self._door_robot("door_link", "crank_handle")
    robot.build_move_blended_cartesian_task(
      [("root", "a"), ("root", "b")],
      motion_type="JOINT",
      excluded_collision_pairs=[("gripper", "printer/crank_handle")],
    )
    calls = move_robot.intrinsic_proto.skills.MotionSegment.call_args_list
    self.assertLen(calls, 2)
    for call in calls:
      (rule,) = call.kwargs["collision_settings"].collision_rules
      (right,) = rule.right
      self.assertFalse(right.HasField("object"))
      self.assertEqual(
        right.object_with_filter.reference.by_name.object_name, "printer"
      )
      self.assertEqual(
        list(right.object_with_filter.entity_filter.entity_names),
        ["crank_handle"],
      )
      self.assertEqual(
        call.kwargs["motion_type"],
        move_robot.intrinsic_proto.skills.MotionSegment.MotionType.JOINT,
      )

  def test_malformed_or_unknown_entity_names_are_rejected(self):
    robot, _ = self._door_robot("door_link", "crank_handle")
    for name, pattern in (
      ("printer/crank_handel", "no entity 'crank_handel'"),
      # would widen the rule to the whole printer
      ("printer/", "must be 'object' or 'object/entity'"),
      ("printer/a/b", "must be 'object' or 'object/entity'"),
      ("/crank_handle", "must be 'object' or 'object/entity'"),
    ):
      with self.subTest(name=name):
        with self.assertRaisesRegex(ValueError, pattern):
          robot.build_move_relative_cartesian_task(
            (0.0, 0.0, -0.06), excluded_collision_pairs=[("gripper", name)]
          )

  def test_preplan_needs_a_move_robot_task(self):
    robot, _ = self._door_robot("crank_handle")
    not_a_move = bt.Task(
      action=bt.PythonScript(function_body="pass"), name="script"
    )
    with self.assertRaisesRegex(ValueError, "needs a move_robot task"):
      robot.build_preplan_task(not_a_move)

  def test_preplan_rejects_a_move_with_blackboard_assignments(self):
    # preplan_motion takes the move's parameters as a plain proto: a value
    # the move reads from the blackboard would be planned as its default.
    robot, _ = self._door_robot("crank_handle")
    preplan = robot._solution.skills.ai.intrinsic.preplan_motion
    # Without the guard, these parameters would unpack fine.
    preplan.intrinsic_proto.skills.MoveRobotParams.wrapped_type = (
      struct_pb2.Struct
    )
    preplan.return_value = bt.PythonScript(function_body="pass")
    call = behavior_call_pb2.BehaviorCall(skill_id="ai.intrinsic.move_robot")
    call.parameters.Pack(struct_pb2.Struct())
    call.assignments.add(
      parameter_path="motion_segments[0].joint_position",
      cel_expression="look.joints",
    )
    action = mock.MagicMock(spec=bt.ActionBase)
    action.proto = call
    move = bt.Task(action=action, name="move")
    self.assertLen(move.proto.task.call_behavior.assignments, 1)
    with self.assertRaisesRegex(ValueError, "without blackboard assignments"):
      robot.build_preplan_task(move)
    preplan.assert_not_called()
    # The same move without the assignment is accepted.
    del call.assignments[:]
    robot.build_preplan_task(bt.Task(action=action, name="move"))
    preplan.assert_called_once()

  def test_preplan_plans_a_sequence_in_order_with_its_attach(self):
    robot, _ = self._door_robot("crank_handle")
    preplan = robot._solution.skills.ai.intrinsic.preplan_motion
    skills_ns = preplan.intrinsic_proto.skills
    skills_ns.MoveRobotParams.wrapped_type = struct_pb2.Struct
    skills_ns.AttachObjectToRobotParams.wrapped_type = struct_pb2.Struct
    preplan.return_value = bt.PythonScript(function_body="pass")

    def task(skill_id: str, name: str) -> bt.Task:
      call = behavior_call_pb2.BehaviorCall(skill_id=skill_id)
      params = struct_pb2.Struct()
      params.update({"name": name})
      call.parameters.Pack(params)
      action = mock.MagicMock(spec=bt.ActionBase)
      action.proto = call
      return bt.Task(action=action, name=name)

    node = robot.build_preplan_task(
      [
        task("ai.intrinsic.move_robot", "in"),
        task("ai.intrinsic.attach_object_to_robot", "attach"),
        task("ai.intrinsic.move_robot", "lift"),
      ],
      name="Plan the pick",
    )
    self.assertEqual(node.name, "Plan the pick")
    calls = skills_ns.PreplanMotionSkillCall.call_args_list
    self.assertEqual(
      [
        (field, params["name"])
        for call in calls
        for field, params in call.kwargs.items()
      ],
      [
        ("move_robot", "in"),
        ("attach_object_to_robot", "attach"),
        ("move_robot", "lift"),
      ],
    )
    self.assertLen(preplan.call_args.kwargs["skills"], 3)
    # Anything else in the sequence is refused, naming the task.
    with self.assertRaisesRegex(
      ValueError, "'ai.omts.open_icon_jaws' \\(open\\)"
    ):
      robot.build_preplan_task([task("ai.omts.open_icon_jaws", "open")])
    with self.assertRaisesRegex(ValueError, "at least one"):
      robot.build_preplan_task([])

  def test_sync_joints_task(self):
    """`robot.sync_joints` becomes one ai.omts.sync_joints_from_icon task;
    without it there is none."""
    solution = mock.MagicMock()
    skill = solution.skills.ai.omts.sync_joints_from_icon
    skill.return_value = bt.PythonScript(function_body="pass")
    base = {
      "arm_part_name": "rebot",
      "tool_object_name": "gripper",
      "tool_frame_name": "tool_frame",
    }
    self.assertIsNone(
      Robot(solution, RobotConfig(**base)).build_sync_joints_task()
    )
    config = load_app_config("configs/rebot/app_config_real_perception.yaml")
    task = Robot(solution, config.robot).build_sync_joints_task()
    self.assertIsInstance(task, bt.Task)
    self.assertEqual(
      task.name, "0. Sync World Joints from ICON (rebot, gripper)"
    )
    kwargs = skill.call_args.kwargs
    self.assertIs(kwargs["icon"], solution.resources["icon"])
    self.assertEqual(
      kwargs["parts"],
      [
        {"icon_part": "arm", "world_object": "rebot"},
        {"icon_part": "gripper", "world_object": "gripper"},
      ],
    )
    # The parameters name fields the skill's proto has.
    proto_fields = {
      f.name
      for f in sync_joints_from_icon_pb2.SyncJointsFromIconParams.DESCRIPTOR.fields
    }
    self.assertLessEqual(set(kwargs), proto_fields)
    part_fields = {
      f.name for f in sync_joints_from_icon_pb2.PartToObject.DESCRIPTOR.fields
    }
    for part in kwargs["parts"]:
      self.assertLessEqual(set(part), part_fields)

  def test_ur_robot_rotation_cone_and_blended_validation(self):
    mock_solution = mock.MagicMock()
    mock_move_robot = mock.MagicMock()
    mock_move_robot.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.move_robot = mock_move_robot

    robot = Robot(
      solution=mock_solution,
      config=RobotConfig(
        arm_part_name="ur_module",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
    )

    cone_task = robot.build_move_cartesian_task(
      target_frame_name="grasp",
      target_object_name="root",
      motion_type="ANY",
      allow_tool_z_rotation=True,
      cone_opening_half_angle=0.15,
      moving_frame_offset=(0.0, 0.0, 0.01),
      target_frame_offset=((0.0, 0.0, 0.02), (0.0, 0.0, 0.0, 1.0)),
    )
    self.assertIsInstance(cone_task, bt.Task)
    segment_kwargs = (
      mock_move_robot.intrinsic_proto.skills.MotionSegment.call_args.kwargs
    )
    self.assertIn("constraint_intersection", segment_kwargs)
    constraints = segment_kwargs["constraint_intersection"].constraints
    self.assertLen(constraints, 2)
    self.assertAlmostEqual(
      constraints[0].position_equality.moving_frame_offset.z, 0.01
    )
    self.assertAlmostEqual(
      constraints[0].position_equality.target_frame_offset.z, 0.02
    )
    self.assertAlmostEqual(
      constraints[1].rotation_cone.cone_opening_half_angle, 0.15
    )

    with self.assertRaisesRegex(
      ValueError, "target_frames must contain at least one target frame"
    ):
      robot.build_move_blended_cartesian_task(target_frames=[])

    with self.assertRaisesRegex(ValueError, "motion_type has 1 entries"):
      robot.build_move_blended_cartesian_task(
        target_frames=[("root", "transit"), ("root", "view")],
        motion_type=["ANY"],
      )

  def test_dio_cnc_machine_wait_for_input_skill_and_fallback(self):
    mock_solution = mock.MagicMock()
    mock_solution.skills.ai.intrinsic.dio_set_output.return_value = (
      bt.PythonScript(function_body="pass")
    )
    mock_wait_input = mock.MagicMock()
    mock_wait_input.return_value = bt.PythonScript(function_body="pass")
    mock_solution.skills.ai.intrinsic.dio_wait_for_input = mock_wait_input

    cfg = MachineConfig(
      door_open_pin=2,
      door_close_pin=3,
      vise_open_pin=4,
      vise_close_pin=5,
      cycle_start_pin=6,
      cycle_complete_input_pin=1,
      device_name="ur_module",
      enclosure_object_name=None,
      vise_object_name=None,
      door_open_joints=(0.4,),
      door_closed_joints=(0.0,),
      vise_open_joints=(0.01, 0.01),
      vise_closed_joints=(0.0, 0.0),
      output_block_name="standard_out",
      input_block_name="standard_in",
    )
    machine = DioCncMachine(solution=mock_solution, config=cfg)
    wait_task = machine.build_wait_cycle_complete_task(timeout_seconds=25.0)
    self.assertIsInstance(wait_task, bt.Task)
    mock_wait_input.assert_called_once()
    self.assertEqual(mock_wait_input.call_args.kwargs["indices"], [1])
    self.assertEqual(mock_wait_input.call_args.kwargs["timeout"], 25.0)

    # Fallback dwell when both dio_wait_for_input and dio_read_input are None
    mock_solution.skills.ai.intrinsic.dio_wait_for_input = None
    mock_solution.skills.ai.intrinsic.dio_read_input = None
    machine_fallback = DioCncMachine(solution=mock_solution, config=cfg)
    fb_task = machine_fallback.build_wait_cycle_complete_task(
      timeout_seconds=5.0
    )
    self.assertIsInstance(fb_task, bt.Task)
    self.assertIn("Fallback Dwell 5.0s", fb_task.name)

  def test_orbbec_vision_proto_builder_fields_and_missing_resources(self):
    class _RealProtoBuilder:
      def __init__(self) -> None:
        self.last_parameters = None

      def create_signature_with_args(self, parameters):
        self.last_parameters = parameters
        return None

    mock_solution = mock.MagicMock()
    real_pb = _RealProtoBuilder()
    mock_solution.proto_builder = real_pb
    mock_solution.resources = {
      "orbbec_camera": mock.MagicMock(types=["CameraConfig"]),
      "nvidia_pose_estimator_service": mock.MagicMock(
        types=["intrinsic_proto.perception.v1.PoseEstimationService"]
      ),
    }
    mock_capture_action = mock.MagicMock(spec=bt.ActionBase)
    mock_capture_action.proto = mock.MagicMock()
    mock_solution.skills.ai.intrinsic.capture_images.return_value = (
      mock_capture_action
    )
    mock_est_action = mock.MagicMock(spec=bt.ActionBase)
    mock_est_action.proto = mock.MagicMock()
    mock_solution.skills.ai.intrinsic.estimate_pose_multi_view.return_value = (
      mock_est_action
    )

    vision_cfg = VisionConfig(
      camera_name="orbbec_camera",
      perception_service_name="nvidia_pose_estimator_service",
      pose_estimator_id="ai.intrinsic.raw_stock_2x3x5_estimator_text",
      scene_object_id="ai.intrinsic.raw_stock_2x3x5",
      sensor_ids=(1, 4),
      min_num_instances=1,
      infeed_mode="perception",
      min_safe_z=0.95,
    )
    vision = OrbbecVision(solution=mock_solution, config=vision_cfg)
    seq_task = vision.build_perception_and_spawn_task(
      approach_offset_z=0.08,
      parent_object="root",
      pregrasp_frame_name="pre_grasp",
      grasp_frame_name="grasp",
      tool_object_name="gripper",
      tool_frame_name="tool_frame",
      max_tries=1,
    )
    # max_tries=1 returns bt.Sequence directly without bt.Retry wrapper
    self.assertIsInstance(seq_task, bt.Sequence)
    self.assertIsNotNone(real_pb.last_parameters)
    self.assertLen(real_pb.last_parameters.fields, 19)
    publish_field = real_pb.last_parameters.fields[-3]
    self.assertEqual(publish_field.name, "publish_grasp_frames")
    self.assertEqual(publish_field.number, 17)
    self.assertEqual(publish_field.type, "bool")
    self.assertTrue(publish_field.arg)
    tilt_field = real_pb.last_parameters.fields[-2]
    self.assertEqual(tilt_field.name, "approach_tilt_degrees")
    self.assertEqual(tilt_field.number, 18)
    self.assertEqual(tilt_field.type, "float")
    self.assertEqual(tilt_field.arg, 0.0)
    symmetry_field = real_pb.last_parameters.fields[-1]
    self.assertEqual(symmetry_field.name, "yaw_symmetry_degrees")
    self.assertEqual(symmetry_field.number, 19)
    self.assertEqual(symmetry_field.arg, 180.0)

    # Missing resources raise ValueError
    mock_solution.resources = {}
    with self.assertRaisesRegex(ValueError, "Camera resource 'orbbec_camera'"):
      OrbbecVision(solution=mock_solution, config=vision_cfg)


if __name__ == "__main__":
  absltest.main()
