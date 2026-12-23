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

"""Unit tests for the door-opening tree, its config section and its runner."""

import contextlib
import dataclasses
import io
import itertools
import math
import os
import pathlib
import tempfile
from typing import Any
from unittest import mock

import yaml
from absl.testing import absltest
from google.protobuf import struct_pb2, text_format
from intrinsic.assets.build_defs import asset_pb2
from intrinsic.assets.proto import id_pb2
from intrinsic.executive.proto import behavior_call_pb2, behavior_tree_pb2
from intrinsic.icon.proto import joint_space_pb2
from intrinsic.math.proto import pose_pb2
from intrinsic.resources.proto import resource_handle_pb2
from intrinsic.skills.proto import equipment_pb2
from intrinsic.solutions import behavior_tree as bt
from intrinsic.solutions import execution, provided
from intrinsic.solutions.internal import resources as sbl_resources
from intrinsic.solutions.internal import skill_generation, skill_utils
from intrinsic.world.proto import (
  object_world_service_pb2,
  object_world_updates_pb2,
)
from intrinsic.world.python import object_world_resources

from src.behaviors import open_door
from src.core import config as config_lib
from src.core import door
from src.core.config import DoorConfig, RobotConfig, load_app_config
from src.hardware.gripper import (
  GripperInterface,
  IconJawsGripper,
  PinchGripper,
)
from src.hardware.robot import Robot
from src.utils.math_utils import create_transform_node_ref
from tools.printer import close_door_bt, open_door_bt

_REBOT_CONFIG = "configs/rebot/app_config.yaml"
_CONTACT = [("gripper", "printer/crank_handle")]
# Test-only fallback look poses (not the cell's).
_LOOK_B = (-0.7, -0.6, -0.9, 0.3, -0.8, -1.5708)
_LOOK_C = (-1.0, -0.5, -0.8, 0.2, -0.9, -1.5708)

# The one equipment slot of move_robot and preplan_motion, as their manifests
# declare it (move_robot_manifest.textproto, preplan_motion_manifest.textproto
# in @intrinsic-core). arm_part and motion_planner_service are parameters
# (an ObjectReference and a ResolvedDependency), not slots.
_ROBOT_SLOT = {
  "robot": ["intrinsic_proto.icon.v1.IconApi", "Icon2PositionPart"]
}

# skill id -> (parameter message, result message or None, resource slots).
_REAL_SKILLS = {
  "ai.intrinsic.move_robot": (
    "intrinsic_proto.skills.MoveRobotParams",
    None,
    _ROBOT_SLOT,
  ),
  "ai.intrinsic.update_world": (
    "intrinsic_proto.skills.UpdateWorldParams",
    None,
    {},
  ),
  "ai.intrinsic.preplan_motion": (
    "intrinsic_proto.skills.PreplanMotionParams",
    None,
    _ROBOT_SLOT,
  ),
  "ai.omts.detect_aruco_markers": (
    "omts.perception.DetectArucoMarkersParams",
    "omts.perception.DetectArucoMarkersResult",
    {},  # the camera is a ResolvedDependency parameter
  ),
  "ai.omts.generate_arc_frames": (
    "omts.motion.GenerateArcFramesParams",
    "omts.motion.GenerateArcFramesResult",
    {},
  ),
}
_RESOURCES = {
  "icon": ("Icon2PositionPart", "intrinsic_proto.icon.v1.IconApi"),
  "motion_planner_service": (
    "intrinsic_proto.motion_planning.MotionPlannerService",
  ),
  "world_service": ("intrinsic_proto.world.ObjectWorldService",),
  "orbbec_camera": ("CameraConfig",),
}


def _fake_action(skill_id: str) -> mock.MagicMock:
  """A skill call bt.Task accepts, with a blackboard-like `result`."""
  action = mock.MagicMock(spec=bt.ActionBase)
  action.proto = behavior_call_pb2.BehaviorCall(skill_id=skill_id)
  if skill_id == "ai.intrinsic.move_robot":
    # Stands in for MoveRobotParams (see _fake_solution's preplan_motion).
    action.proto.parameters.Pack(struct_pb2.Struct())
  action.result = mock.MagicMock(name=f"{skill_id}.result")
  return action


def _printer_object(*entity_names: str) -> mock.NonCallableMock:
  """A world object whose FULL-view proto has the given entities."""
  world_object = mock.NonCallableMock(spec=["proto"])
  world_object.proto = object_world_service_pb2.Object(
    name="printer",
    entities={
      f"e{i}": object_world_service_pb2.Entity(name=name)
      for i, name in enumerate(entity_names)
    },
  )
  return world_object


def _fake_solution() -> mock.MagicMock:
  """A solution whose skills return fake actions, recording the calls."""
  solution = mock.MagicMock()
  solution.world.list_object_names.return_value = ["gripper", "printer"]
  solution.world.get_object.return_value = _printer_object(
    "base_link", "door_link", "crank_handle"
  )
  skills = {
    "ai.omts.detect_aruco_markers": (
      solution.skills.ai.omts.detect_aruco_markers
    ),
    "ai.omts.generate_arc_frames": solution.skills.ai.omts.generate_arc_frames,
    "ai.intrinsic.update_world": solution.skills.ai.intrinsic.update_world,
    "ai.intrinsic.move_robot": solution.skills.ai.intrinsic.move_robot,
    "ai.intrinsic.preplan_motion": (
      solution.skills.ai.intrinsic.preplan_motion
    ),
    "ai.intrinsic.control_pinch_gripper": (
      solution.skills.ai.intrinsic.control_pinch_gripper
    ),
  }
  solution.actions = {skill_id: [] for skill_id in skills}

  def make(skill_id):
    def side_effect(*args, **kwargs):
      del args, kwargs
      action = _fake_action(skill_id)
      solution.actions[skill_id].append(action)
      return action

    return side_effect

  for skill_id, skill in skills.items():
    skill.side_effect = make(skill_id)
  # Robot.build_preplan_task reads the move's parameters into this type.
  preplan = solution.skills.ai.intrinsic.preplan_motion
  preplan.intrinsic_proto.skills.MoveRobotParams.wrapped_type = (
    struct_pb2.Struct
  )
  return solution


def _named_node(*args, **kwargs) -> bt.Node:
  del args
  return bt.Sequence(name=kwargs.get("name", "mock"), children=[])


def _mock_robot() -> mock.MagicMock:
  robot = mock.MagicMock(spec=Robot)
  for builder in (
    robot.build_move_joint_task,
    robot.build_move_cartesian_task,
    robot.build_move_blended_cartesian_task,
    robot.build_move_relative_cartesian_task,
    robot.build_preplan_task,
  ):
    builder.side_effect = _named_node
  return robot


def _swing_calls(robot: mock.MagicMock) -> list[Any]:
  """The robot's blended-move calls that are door swings."""
  return [
    c
    for c in robot.build_move_blended_cartesian_task.call_args_list
    if c.kwargs["name"].startswith("Door: swing to")
  ]


def _mock_gripper() -> mock.MagicMock:
  gripper = mock.MagicMock(spec=GripperInterface)
  gripper.build_open_task.side_effect = _named_node
  gripper.build_close_task.side_effect = _named_node
  return gripper


def _child_nodes(
  node: behavior_tree_pb2.BehaviorTree.Node,
) -> list[behavior_tree_pb2.BehaviorTree.Node]:
  """Children in execution order, a condition's tree before its node."""
  children = list(node.sequence.children) + [
    t.node for t in node.fallback.tries
  ]
  for branch in node.selector.branches:
    if branch.condition.HasField("behavior_tree"):
      children.append(branch.condition.behavior_tree.root)
    children.append(branch.node)
  if node.HasField("branch"):
    branch = node.branch
    if getattr(branch, "if").HasField("behavior_tree"):
      children.append(getattr(branch, "if").behavior_tree.root)
    children += [branch.then, getattr(branch, "else")]
  return children


def _skill_ids(node: behavior_tree_pb2.BehaviorTree.Node) -> list[str]:
  """Skill ids of all task nodes under `node`, depth first."""
  ids = []
  if node.HasField("task") and node.task.HasField("call_behavior"):
    ids.append(node.task.call_behavior.skill_id)
  for child in _child_nodes(node):
    ids += _skill_ids(child)
  return ids


class OpenDoorTreeTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    # One look pose and no home: these tests are about the swing, grasp and
    # release; the look-pose fallbacks and the home of the committed config
    # have their own tests.
    self.door_cfg = dataclasses.replace(
      load_app_config(_REBOT_CONFIG).door,
      look_joints_fallbacks=(),
      home_joint_configuration=None,
    )
    self.solution = _fake_solution()
    self.robot = _mock_robot()
    self.gripper = _mock_gripper()

  def _build(self, door_cfg: DoorConfig | None = None) -> bt.Sequence:
    return open_door.build_open_door_tree(
      self.solution,
      self.robot,
      self.gripper,
      door_cfg or self.door_cfg,
    )

  def test_top_level_steps_in_order(self):
    root = self._build()
    self.assertIsInstance(root, bt.Sequence)
    self.assertEqual(root.name, "Open the printer door")
    self.assertEqual(
      [child.name for child in root.children],
      [
        # Open first: a handle held since an earlier failed run is let go
        # before the arm moves.
        "Door: open the gripper",
        "Door: look at the marker and locate the printer",
        "Door: generate the arc frames (90 deg, 36 waypoints)",
        "Door: move to the pre-grasp (ANY)",
        "Door: move to the grasp (4 points, JOINT)",
        "Door: close on the handle",
        "Door: the longest swing that can be planned",
        "Door: release the handle",
        "Door: retreat 6.0 cm (-Z tool)",
      ],
    )
    self.assertIsInstance(root.children[1], bt.Fallback)
    self.assertIsInstance(root.children[6], bt.Selector)

  def test_look_moves_to_the_configured_joints(self):
    self._build()
    call = self.robot.build_move_joint_task.call_args
    target = call.args[0]
    self.assertIsInstance(target, joint_space_pb2.JointVec)
    self.assertSequenceAlmostEqual(
      list(target.joints), [0.6554, 0.1284, 1.5244, -1.1573, 0.9682, -0.3725]
    )
    # free to route around the printer from wherever the arm starts
    self.assertEqual(call.kwargs["motion_type"], "ANY")
    # Fully collision checked: an arm left touching the handle fails here.
    self.assertIsNone(call.kwargs.get("excluded_collision_pairs"))

  def test_locate_writes_the_detected_pose_through_the_blackboard(self):
    root = self._build()
    look, locate = root.children[1].tries[0].node.children
    self.assertEqual(look.name, "Door: look at the marker")
    self.assertEqual(
      [child.name for child in locate.children],
      [
        "Door: detect the printer's marker",
        "Door: write the measured printer pose",
      ],
    )
    detect_skill = self.solution.skills.ai.omts.detect_aruco_markers
    kwargs = detect_skill.call_args.kwargs
    self.assertIs(kwargs["camera"], self.solution.resources["orbbec_camera"])
    self.assertEqual(kwargs["rgb_sensor"], "rgb")
    self.assertEqual(kwargs["marker_ids"], [1])
    self.assertAlmostEqual(kwargs["marker_size_m"], 0.074)
    (pose,) = kwargs["printer_t_marker"]
    self.assertIsInstance(pose, pose_pb2.Pose)
    self.assertAlmostEqual(pose.position.y, 0.2457)
    self.assertAlmostEqual(pose.orientation.y, math.sqrt(0.5))

    detect = self.solution.actions["ai.omts.detect_aruco_markers"][0]
    world_ns = self.solution.skills.ai.intrinsic.update_world.intrinsic_proto
    request = world_ns.world.UpdateTransformRequest.call_args.kwargs
    printer = create_transform_node_ref("printer")
    self.assertEqual(request["node_a"], create_transform_node_ref("root"))
    self.assertEqual(request["node_b"], printer)
    self.assertEqual(request["node_to_update"], printer)
    self.assertIs(request["a_t_b"], detect.result.root_t_printer)

  def test_detect_false_omits_the_locate_step(self):
    cfg = dataclasses.replace(
      self.door_cfg,
      detect=False,
      look_joints_fallbacks=(_LOOK_B, _LOOK_C),
    )
    root = self._build(cfg)
    names = [child.name for child in root.children]
    self.assertNotIn("Door: look at the marker and locate the printer", names)
    self.assertEqual(names[1], "Door: look at the marker")
    self.assertLen(names, 9)
    self.solution.skills.ai.omts.detect_aruco_markers.assert_not_called()
    # One look move, to look_joints: the fallbacks are only for detection.
    (call,) = self.robot.build_move_joint_task.call_args_list
    self.assertSequenceAlmostEqual(
      list(call.args[0].joints), list(self.door_cfg.look_joints)
    )

  def test_move_to_look_false_starts_from_where_the_arm_is(self):
    cfg = dataclasses.replace(self.door_cfg, detect=False)
    root = open_door.build_open_door_tree(
      self.solution, self.robot, self.gripper, cfg, move_to_look=False
    )
    names = [child.name for child in root.children]
    self.assertNotIn("Door: look at the marker", names)
    self.assertStartsWith(names[1], "Door: generate the arc frames")
    self.assertLen(names, 8)
    self.robot.build_move_joint_task.assert_not_called()

  def test_radial_origin_frame_reaches_the_arc_skill(self):
    cfg = dataclasses.replace(
      self.door_cfg,
      radial_origin_object_name="root",
      radial_origin_frame_name="side_origin",
    )
    self._build(cfg)
    kwargs = self.solution.skills.ai.omts.generate_arc_frames.call_args.kwargs
    self.assertEqual(
      kwargs["radial_origin_frame"],
      create_transform_node_ref("root", "side_origin"),
    )

  def test_arc_frames_come_from_generate_arc_frames(self):
    self._build()
    arc_skill = self.solution.skills.ai.omts.generate_arc_frames
    arc_skill.assert_called_once()
    kwargs = arc_skill.call_args.kwargs
    self.assertEqual(
      kwargs["pivot_frame"],
      create_transform_node_ref("printer", "door_hinge_axis"),
    )
    self.assertEqual(
      kwargs["grip_frame"], create_transform_node_ref("printer", "handle_grip")
    )
    self.assertEqual(
      kwargs["radial_origin_frame"], create_transform_node_ref("root")
    )
    # Opening by theta is -theta about the hinge's +z.
    self.assertEqual(kwargs["total_angle_deg"], -90.0)
    self.assertEqual(kwargs["num_waypoints"], 36)
    self.assertEqual(kwargs["grip_depth_m"], 0.015)
    self.assertEqual(kwargs["approach_offset_m"], 0.06)
    self.assertEqual(kwargs["frame_prefix"], "door_arc")
    orientation_cls = arc_skill.omts.motion.ToolOrientation
    # The grip's turn on the bar capped, so the gripper ends square to the
    # door (its body clear of the stock handle's rail).
    orientation_cls.assert_called_once_with(
      mode=orientation_cls.Mode.RADIAL,
      azimuth_deg=0.0,
      pitch_deg=0.0,
      end_angle_to_radius_deg=-87.0,
    )
    self.assertIs(kwargs["orientation"], orientation_cls.return_value)

  def test_without_a_cap_the_orientation_has_none(self):
    self.door_cfg = dataclasses.replace(
      self.door_cfg, end_angle_to_radius_deg=None
    )
    self._build()
    orientation_cls = self.solution.skills.ai.omts.generate_arc_frames.omts.motion.ToolOrientation
    orientation_cls.assert_called_once_with(
      mode=orientation_cls.Mode.RADIAL, azimuth_deg=0.0, pitch_deg=0.0
    )

  def test_grasp_approaches_the_generated_frames(self):
    self._build()
    calls = self.robot.build_move_cartesian_task.call_args_list
    self.assertEqual(
      [
        (
          c.kwargs["target_frame_name"],
          c.kwargs["target_object_name"],
          c.kwargs["motion_type"],
          c.kwargs.get("excluded_collision_pairs"),
        )
        for c in calls
      ],
      # The pre-grasp does not touch the handle: fully checked.
      [("door_arc_pregrasp", "root", "ANY", None)],
    )
    # Then the grasp: one JOINT move through the grasp frame backed off along
    # its Z (the tool's approach axis) 45, 30 and 15 mm, then the grasp
    # itself; not LINEAR, which fails at the reBot's singular grasp.
    approach = self.robot.build_move_blended_cartesian_task.call_args_list[0]
    self.assertEqual(approach.args[0], [("root", "door_arc_grasp")] * 4)
    self.assertEqual(approach.kwargs["motion_type"], "JOINT")
    self.assertEqual(approach.kwargs["excluded_collision_pairs"], _CONTACT)
    self.assertEqual(approach.kwargs["joint_tightness_rad"], 0.05)
    offsets = approach.kwargs["target_frame_offsets"]
    self.assertIsNone(offsets[-1])
    for offset, back in zip(offsets[:-1], (0.045, 0.03, 0.015), strict=True):
      (x, y, z), quaternion = offset
      self.assertEqual((x, y), (0.0, 0.0))
      self.assertAlmostEqual(z, -back)
      self.assertEqual(quaternion, (0.0, 0.0, 0.0, 1.0))
    self.assertEqual(
      [c.kwargs["name"] for c in self.gripper.build_close_task.call_args_list],
      ["Door: close on the handle"],
    )

  def _swing_branches(
    self, root: bt.Sequence
  ) -> tuple[list[bt.Selector.Branch], Any]:
    """The swing Selector's conditional branches and its final give-up."""
    selector = root.children[6]
    self.assertIsInstance(selector, bt.Selector)
    *branches, last = selector.branches
    # The give-up is the last branch, its condition always true.
    self.assertIsInstance(last.condition, bt.Blackboard)
    self.assertEqual(last.condition.proto.blackboard.cel_expression, "true")
    for branch in branches:
      self.assertIsInstance(branch.condition, bt.SubTreeCondition)
    return branches, last.node

  def test_swing_alternatives_longest_first_each_setting_the_belief_door(
    self,
  ):
    root = self._build()
    branches, give_up = self._swing_branches(root)
    self.assertEqual(
      [branch.node.name for branch in branches],
      [f"Door: swing to {angle} deg" for angle in (90, 60)],
    )
    self.assertEqual(give_up.name, "Door: no swing plannable")
    blended = _swing_calls(self.robot)
    self.assertEqual([len(c.args[0]) for c in blended], [36, 24])
    for call in blended:
      frames = call.args[0]
      self.assertEqual(frames[0], ("root", "door_arc_wp_00"))
      self.assertEqual(
        frames[-1], ("root", f"door_arc_wp_{len(frames) - 1:02d}")
      )
      self.assertEqual(call.kwargs["motion_type"], "JOINT")
      self.assertEqual(call.kwargs["joint_tightness_rad"], 0.05)
      self.assertEqual(call.kwargs["excluded_collision_pairs"], _CONTACT)

    for branch in branches:
      run = branch.node
      self.assertIsInstance(run, bt.Fallback)
      self.assertLen(run.tries, 2)
      swing_and_record = run.tries[0].node
      self.assertLen(swing_and_record.children, 2)
      # the belief write is best effort: a Fallback ending in a no-op success,
      # so its failure cannot trigger the release-and-fail child
      record = swing_and_record.children[1]
      self.assertIsInstance(record, bt.Fallback)
      self.assertIsInstance(record.tries[0].node, bt.Task)
      self.assertIsInstance(record.tries[1].node, bt.Sequence)
      self.assertEmpty(record.tries[1].node.children)
    updates = [
      c.kwargs["update"]
      for c in self.solution.skills.ai.intrinsic.update_world.call_args_list
      if isinstance(
        c.kwargs["update"], object_world_updates_pb2.ObjectWorldUpdate
      )
    ]
    self.assertLen(updates, 2)
    for update, angle in zip(updates, (90.0, 60.0), strict=True):
      joint = update.update_object_joint
      self.assertEqual(joint.object.by_name.object_name, "printer")
      self.assertEqual(joint.joint_name, "door_hinge")
      self.assertAlmostEqual(
        joint.joint_position, 1.5708 - math.radians(angle), places=9
      )

  def test_each_swing_runs_only_if_a_preplan_of_it_succeeds(self):
    # Only a planning failure (no motion, the arm still at the grasp) may hand
    # over to a shorter swing; a Fallback would also do so after a swing
    # stopped half way, restarting at wp_00 with the door partly open.
    root = self._build()
    branches, _ = self._swing_branches(root)
    swings = [c.kwargs["name"] for c in _swing_calls(self.robot)]
    preplans = self.robot.build_preplan_task.call_args_list
    self.assertLen(preplans, 2)
    for branch, preplan, swing_name in zip(
      branches, preplans, swings, strict=True
    ):
      self.assertIsInstance(branch.condition, bt.SubTreeCondition)
      plan_task = branch.condition.tree.root
      self.assertEqual(plan_task.name, preplan.kwargs["name"])
      # The preplan is of exactly the swing the branch then runs.
      swing = branch.node.tries[0].node.children[0]
      self.assertIs(preplan.args[0], swing)
      self.assertEqual(swing.name, swing_name)

  def test_a_swing_failing_while_executing_releases_backs_off_and_fails(self):
    root = self._build()
    branches, _ = self._swing_branches(root)
    for branch, angle in zip(branches, (90, 60), strict=True):
      give_up = branch.node.tries[1].node
      why = f"swing to {angle} deg failed"
      self.assertEqual(
        [child.name for child in give_up.children],
        [
          f"Door: release the handle ({why})",
          f"Door: back off the handle ({why})",
          f"Door: not opened ({why})",
        ],
      )
      self.assertIsInstance(give_up.children[2], bt.Fail)

  def test_no_swing_releases_backs_off_and_fails(self):
    _, give_up = self._swing_branches(self._build())
    self.assertEqual(
      [child.name for child in give_up.children],
      [
        "Door: release the handle (no swing plannable)",
        "Door: back off the handle (no swing plannable)",
        "Door: not opened (no swing plannable)",
      ],
    )
    self.assertIsInstance(give_up.children[2], bt.Fail)
    # At the grasp: back through the approach's points (JOINT), to the
    # pre-grasp.
    (back_off,) = [
      c
      for c in self.robot.build_move_blended_cartesian_task.call_args_list
      if c.kwargs["name"] == "Door: back off the handle (no swing plannable)"
    ]
    self.assertEqual(back_off.kwargs["motion_type"], "JOINT")
    self.assertEqual(back_off.kwargs["excluded_collision_pairs"], _CONTACT)
    self.assertEqual(
      [o[0][2] for o in back_off.kwargs["target_frame_offsets"]],
      [-0.015, -0.03, -0.045, -0.06],
    )

  def test_retreats_back_along_the_tool_after_release(self):
    self._build()
    retreats = self.robot.build_move_relative_cartesian_task.call_args_list
    # one per failed swing (the arm anywhere on the arc) and the main path;
    # the no-swing branch backs off from the grasp through the approach's
    # points instead
    self.assertLen(retreats, 3)
    for call in retreats:
      self.assertEqual(call.kwargs["translation"], (0.0, 0.0, -0.06))
      self.assertEqual(call.kwargs["motion_type"], "LINEAR")
      self.assertEqual(call.kwargs["excluded_collision_pairs"], _CONTACT)
    self.assertEqual(
      [c.kwargs["name"] for c in self.gripper.build_open_task.call_args_list],
      ["Door: open the gripper"]
      + [
        f"Door: release the handle (swing to {angle} deg failed)"
        for angle in (90, 60)
      ]
      + [
        "Door: release the handle (no swing plannable)",
        "Door: release the handle",
      ],
    )

  def test_tree_proto_names_only_installed_skills(self):
    tree = bt.BehaviorTree(name="door", root=self._build())
    ids = _skill_ids(tree.proto.root)
    self.assertEqual(
      ids,
      [
        "ai.omts.detect_aruco_markers",
        "ai.intrinsic.update_world",
        "ai.omts.generate_arc_frames",
        "ai.intrinsic.update_world",
        "ai.intrinsic.update_world",
      ],
    )


class LookPosesTest(absltest.TestCase):
  """The look-and-locate step: one try per look pose, then a failure."""

  def setUp(self):
    super().setUp()
    # No home: _look_targets reads every joint move (StopPointsAndHomeTest
    # covers the home).
    self.door_cfg = dataclasses.replace(
      load_app_config(_REBOT_CONFIG).door, home_joint_configuration=None
    )
    self.solution = _fake_solution()
    self.robot = _mock_robot()
    self.gripper = _mock_gripper()

  def _look_step(self, *fallbacks) -> bt.Fallback:
    cfg = dataclasses.replace(self.door_cfg, look_joints_fallbacks=fallbacks)
    root = open_door.build_open_door_tree(
      self.solution, self.robot, self.gripper, cfg
    )
    # Right after the gripper opens and before anything approaches the door.
    self.assertEqual(root.children[0].name, "Door: open the gripper")
    self.assertEqual(
      root.children[2].name,
      "Door: generate the arc frames (90 deg, 36 waypoints)",
    )
    look = root.children[1]
    self.assertIsInstance(look, bt.Fallback)
    return look

  def _look_targets(self) -> list[list[float]]:
    return [
      list(c.args[0].joints)
      for c in self.robot.build_move_joint_task.call_args_list
    ]

  def test_one_pose_keeps_the_single_look_nodes(self):
    look = self._look_step()
    self.assertLen(look.tries, 2)
    attempt = look.tries[0].node
    self.assertIsInstance(attempt, bt.Sequence)
    move, locate = attempt.children
    self.assertEqual(move.name, "Door: look at the marker")
    self.assertEqual(locate.name, "Door: locate the printer")
    self.assertEqual(
      [child.name for child in locate.children],
      [
        "Door: detect the printer's marker",
        "Door: write the measured printer pose",
      ],
    )
    self.assertEqual(self._look_targets(), [list(self.door_cfg.look_joints)])
    fail = look.tries[1].node
    self.assertIsInstance(fail, bt.Fail)
    self.assertIn("(door.look_joints)", fail.failure_message)

  def test_fallback_poses_are_tried_in_order_after_look_joints(self):
    for fallbacks in ((_LOOK_B,), (_LOOK_B, _LOOK_C), (_LOOK_C, _LOOK_B)):
      with self.subTest(fallbacks=fallbacks):
        self.setUp()
        look = self._look_step(*fallbacks)
        n = 1 + len(fallbacks)
        self.assertLen(look.tries, n + 1)
        self.assertEqual(
          self._look_targets(),
          [list(self.door_cfg.look_joints)] + [list(p) for p in fallbacks],
        )
        detects = self.solution.actions["ai.omts.detect_aruco_markers"]
        self.assertLen(detects, n)
        requests = self.solution.skills.ai.intrinsic.update_world
        writes = requests.intrinsic_proto.world.UpdateTransformRequest
        self.assertLen(writes.call_args_list, n)
        for i in range(n):
          attempt = look.tries[i].node
          suffix = f" (pose {i + 1}/{n})"
          self.assertEqual(attempt.name, f"Door: look and locate{suffix}")
          move, locate = attempt.children
          self.assertEqual(move.name, f"Door: look at the marker{suffix}")
          # The marker is detected and the pose written in each try, the
          # write last and from that try's own detection.
          detect, write = locate.children
          self.assertEqual(
            detect.name, f"Door: detect the printer's marker{suffix}"
          )
          self.assertEqual(
            write.name, f"Door: write the measured printer pose{suffix}"
          )
          self.assertIs(
            writes.call_args_list[i].kwargs["a_t_b"],
            detects[i].result.root_t_printer,
          )
        fail = look.tries[n].node
        self.assertIsInstance(fail, bt.Fail)
        labels = ["door.look_joints"] + [
          f"door.look_joints_fallbacks[{i}]" for i in range(len(fallbacks))
        ]
        self.assertIn(f"({', '.join(labels)})", fail.failure_message)
        self.assertIn("did not approach the door", fail.failure_message)

  def test_no_pose_locating_the_printer_fails_before_any_approach(self):
    look = self._look_step(_LOOK_B, _LOOK_C)
    # The last try always fails, so the step (and the tree) fails when every
    # look pose did; the only moves before it are the fully checked looks.
    self.assertIsInstance(look.tries[-1].node, bt.Fail)
    for call in self.robot.build_move_joint_task.call_args_list:
      self.assertIsNone(call.kwargs.get("excluded_collision_pairs"))
    proto = look.proto
    self.assertLen(proto.fallback.tries, 4)
    self.assertTrue(proto.fallback.tries[-1].node.HasField("fail"))
    for attempt in proto.fallback.tries[:-1]:
      self.assertFalse(attempt.HasField("condition"))
      self.assertTrue(attempt.node.HasField("sequence"))


class ApproachDistancesTest(absltest.TestCase):
  """The approach's points: equal steps of at most APPROACH_STEP_M."""

  def _distances(self, offset: float) -> list[float]:
    cfg = dataclasses.replace(
      load_app_config(_REBOT_CONFIG).door, approach_offset_m=offset
    )
    return open_door.approach_distances(cfg)

  def test_the_configured_approach(self):
    for got, want in zip(
      self._distances(0.06), (0.045, 0.03, 0.015, 0.0), strict=True
    ):
      self.assertAlmostEqual(got, want)

  def test_steps_never_exceed_the_step_and_end_at_the_grasp(self):
    for offset in (0.01, 0.015, 0.016, 0.05, 0.1):
      with self.subTest(offset=offset):
        distances = self._distances(offset)
        self.assertEqual(distances[-1], 0.0)
        steps = [offset - distances[0]] + [
          a - b for a, b in itertools.pairwise(distances)
        ]
        for step in steps:
          self.assertLessEqual(step, open_door.APPROACH_STEP_M + 1e-12)
          self.assertAlmostEqual(step, steps[0])


class StopPointsAndHomeTest(absltest.TestCase):
  """The tree cut short (`stop_after`) and ending at home."""

  def setUp(self):
    super().setUp()
    self.door_cfg = dataclasses.replace(
      load_app_config(_REBOT_CONFIG).door,
      look_joints_fallbacks=(),
      home_joint_configuration=None,
    )
    self.home_cfg = dataclasses.replace(
      self.door_cfg, home_joint_configuration="home"
    )
    self.solution = _fake_solution()
    self.robot = _mock_robot()
    self.gripper = _mock_gripper()

  def _names(self, door_cfg: DoorConfig, stop_after: str) -> list[str]:
    root = open_door.build_open_door_tree(
      self.solution, self.robot, self.gripper, door_cfg, stop_after=stop_after
    )
    return [child.name for child in root.children]

  def test_the_stop_points_are_in_tree_order(self):
    self.assertEqual(open_door.STOP_POINTS, ("locate", "approach", "swing"))

  def test_stop_after_locate_generates_the_frames_and_goes_home(self):
    self.assertEqual(
      self._names(self.home_cfg, "locate"),
      [
        "Door: open the gripper",
        "Door: look at the marker and locate the printer",
        "Door: generate the arc frames (90 deg, 36 waypoints)",
        "Door: go home (stop after locate)",
      ],
    )
    self.gripper.build_close_task.assert_not_called()
    self.robot.build_move_blended_cartesian_task.assert_not_called()

  def test_stop_after_approach_backs_off_open_and_goes_home(self):
    self.assertEqual(
      self._names(self.home_cfg, "approach")[3:],
      [
        "Door: move to the pre-grasp (ANY)",
        "Door: move to the grasp (4 points, JOINT)",
        "Door: back off the handle (stop after approach)",
        "Door: go home (stop after approach)",
      ],
    )
    # the jaws stay open: no close, no swing
    self.gripper.build_close_task.assert_not_called()
    self.assertEmpty(_swing_calls(self.robot))
    # the back-off may touch the bar, like every back-off, and goes back
    # through the approach's points to the pre-grasp
    self.robot.build_move_relative_cartesian_task.assert_not_called()
    approach, back_off = (
      self.robot.build_move_blended_cartesian_task.call_args_list
    )
    self.assertEqual(back_off.kwargs["excluded_collision_pairs"], _CONTACT)
    self.assertEqual(back_off.kwargs["motion_type"], "JOINT")
    there = [o and o[0][2] for o in approach.kwargs["target_frame_offsets"]]
    back = [o[0][2] for o in back_off.kwargs["target_frame_offsets"]]
    self.assertEqual(back[:-1], there[-2::-1])
    self.assertAlmostEqual(back[-1], -0.06)

  def test_without_a_home_the_stops_end_at_their_last_move(self):
    self.assertEqual(
      self._names(self.door_cfg, "locate")[-1],
      "Door: generate the arc frames (90 deg, 36 waypoints)",
    )
    self.assertEqual(
      self._names(self.door_cfg, "approach")[-1],
      "Door: back off the handle (stop after approach)",
    )

  def test_the_whole_tree_ends_at_home_after_the_retreat(self):
    names = self._names(self.home_cfg, "swing")
    self.assertEqual(
      names[-3:],
      [
        "Door: release the handle",
        "Door: retreat 6.0 cm (-Z tool)",
        "Door: go home",
      ],
    )
    # fully checked: a move to the named configuration, free to route
    # around the printer (ANY: a straight joint path from the pre-grasp
    # runs into it)
    home = self.robot.build_move_joint_task.call_args_list[-1]
    self.assertEqual(home.args, ("home",))
    self.assertNotIn("excluded_collision_pairs", home.kwargs)
    self.assertEqual(home.kwargs["motion_type"], "ANY")

  def test_every_give_up_goes_home_before_failing(self):
    root = open_door.build_open_door_tree(
      self.solution, self.robot, self.gripper, self.home_cfg
    )
    *swings, nothing = root.children[6].branches
    give_ups = [branch.node.tries[1].node for branch in swings]
    give_ups.append(nothing.node)
    self.assertLen(give_ups, 3)  # 90 and 60 deg failing, nothing plannable
    for give_up in give_ups:
      names = [child.name for child in give_up.children]
      self.assertTrue(names[1].startswith("Door: back off the handle"))
      self.assertTrue(names[2].startswith("Door: go home ("), names)
      self.assertIsInstance(give_up.children[3], bt.Fail)

  def test_an_unknown_stop_point_is_refused(self):
    with self.assertRaisesRegex(ValueError, "stop_after"):
      self._names(self.door_cfg, "grasp")


class SwingAlternativesTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.door_cfg = load_app_config(_REBOT_CONFIG).door

  def _alternatives(self, **changes) -> list[tuple[int, float]]:
    cfg = dataclasses.replace(self.door_cfg, **changes)
    return [
      (a.num_waypoints, a.angle_deg) for a in open_door.swing_alternatives(cfg)
    ]

  def test_fallbacks_snap_to_the_full_arcs_waypoints(self):
    self.assertEqual(
      self._alternatives(fallback_deg=(75.0, 60.0, 45.0)),
      [(36, 90.0), (30, 75.0), (24, 60.0), (18, 45.0)],
    )

  def test_a_lower_target_skips_fallbacks_at_or_beyond_it(self):
    self.assertEqual(
      self._alternatives(
        target_deg=60.0, num_waypoints=24, fallback_deg=(75.0, 60.0, 45.0)
      ),
      [(24, 60.0), (18, 45.0)],
    )

  def test_repeats_are_dropped_and_the_first_waypoint_is_the_minimum(self):
    self.assertEqual(
      self._alternatives(fallback_deg=(89.9, 1.0, 60.0, 60.5)),
      [(36, 90.0), (24, 60.0), (1, 2.5)],
    )

  def test_hinge_position_from_angle(self):
    self.assertAlmostEqual(open_door.hinge_position(self.door_cfg, 0.0), 1.5708)
    self.assertAlmostEqual(
      open_door.hinge_position(self.door_cfg, 45.0), 1.5708 - math.pi / 4
    )
    self.assertAlmostEqual(
      open_door.hinge_position(self.door_cfg, 90.0), 0.0, places=5
    )

  def test_frame_names_match_the_skill_contract(self):
    self.assertEqual(open_door.pregrasp_frame_name("arc"), "arc_pregrasp")
    self.assertEqual(open_door.grasp_frame_name("arc"), "arc_grasp")
    self.assertEqual(open_door.waypoint_frame_name("arc", 7), "arc_wp_07")


def _quaternion_matrix(q) -> list[list[float]]:
  x, y, z, w = q
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
    [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
    [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
  ]


class DoorGripperTest(absltest.TestCase):
  """open_door_bt's gripper: the shared factory, with the door's width."""

  def setUp(self):
    super().setUp()
    self.config = load_app_config(_REBOT_CONFIG)
    jaws = load_app_config("configs/rebot/app_config_real.yaml").gripper
    self.jaws_config = dataclasses.replace(self.config, gripper=jaws)
    self.solution = mock.MagicMock()

  def test_icon_jaws_take_the_door_widths(self):
    door_cfg = dataclasses.replace(
      self.config.door, close_width_m=0.010, open_width_m=0.050
    )
    gripper = open_door_bt.build_door_gripper(
      self.solution, self.jaws_config, door_cfg
    )
    self.assertIsInstance(gripper, IconJawsGripper)
    self.assertEqual(gripper._close_width, 0.010)
    self.assertEqual(gripper._open_width, 0.050)

  def test_the_pick_hold_range_does_not_bind_the_door_widths(self):
    # The pick's hold range (37.5-42 mm on the real perception config) lies
    # between the pick's widths; a door opening of 40 mm would break it.
    jaws = load_app_config(
      "configs/rebot/app_config_real_perception.yaml"
    ).gripper
    self.assertIsNotNone(jaws.hold_min_width_m)
    door_cfg = dataclasses.replace(
      self.config.door, close_width_m=0.010, open_width_m=0.040
    )
    gripper = open_door_bt.build_door_gripper(
      self.solution, dataclasses.replace(self.config, gripper=jaws), door_cfg
    )
    self.assertIsInstance(gripper, IconJawsGripper)
    self.assertEqual(gripper._open_width, 0.040)

  def test_without_door_widths_the_gripper_keeps_its_own(self):
    door_cfg = dataclasses.replace(self.config.door, open_width_m=None)
    gripper = open_door_bt.build_door_gripper(
      self.solution, self.jaws_config, door_cfg
    )
    self.assertIsInstance(gripper, IconJawsGripper)
    self.assertEqual(
      gripper._close_width, self.jaws_config.gripper.close_width_m
    )
    self.assertEqual(gripper._open_width, self.jaws_config.gripper.open_width_m)

  def test_a_door_close_width_needs_icon_jaws(self):
    door_cfg = dataclasses.replace(self.config.door, close_width_m=0.010)
    with self.assertRaisesRegex(ValueError, "icon_jaws"):
      open_door_bt.build_door_gripper(self.solution, self.config, door_cfg)

  def test_a_door_open_width_needs_jaws_or_pinch(self):
    dio = dataclasses.replace(
      self.config,
      gripper=config_lib.GripperConfig(
        type="dio",
        dio_open_pin=0,
        dio_close_pin=1,
        dio_output_block_name="out",
      ),
    )
    with self.assertRaisesRegex(ValueError, "'icon_jaws' or 'pinch'"):
      open_door_bt.build_door_gripper(self.solution, dio, self.config.door)

  def test_the_sim_cell_gets_its_pinch_gripper(self):
    door_cfg = dataclasses.replace(self.config.door, open_width_m=None)
    gripper = open_door_bt.build_door_gripper(
      self.solution, self.config, door_cfg
    )
    self.assertIsInstance(gripper, PinchGripper)

  def test_the_pinch_gripper_opens_then_sets_the_belief_width(self):
    gripper = open_door_bt.build_door_gripper(
      self.solution, self.config, self.config.door
    )
    self.assertIsInstance(gripper, open_door.BeliefOpenWidthGripper)
    self.solution.skills.ai.intrinsic.control_pinch_gripper.return_value = (
      bt.PythonScript(function_body="pass")
    )
    self.solution.skills.ai.intrinsic.update_world.return_value = (
      bt.PythonScript(function_body="pass")
    )
    node = gripper.build_open_task(name="Door: release the handle")
    self.assertIsInstance(node, bt.Sequence)
    self.assertEqual(node.name, "Door: release the handle")
    pinch, belief = node.children
    self.assertEqual(pinch.name, "Door: release the handle")
    self.assertEqual(belief.name, "Belief fingers at 50 mm")
    update = self.solution.skills.ai.intrinsic.update_world.call_args.kwargs[
      "update"
    ].update_object_joints
    self.assertEqual(update.object.by_name.object_name, "gripper")
    self.assertEqual(list(update.joint_names), ["joint_left", "joint_right"])
    self.assertEqual(list(update.joint_positions), [0.025, 0.025])
    # A close is the pinch gripper's own.
    self.assertEqual(
      gripper.build_close_task(name="Door: close").name, "Door: close"
    )


class DoorCycleNodesTest(absltest.TestCase):
  """The opening and closing trees around a cycle (cycle.with_door;
  research/CLUSTER_DOOR_CYCLE.md)."""

  def setUp(self):
    super().setUp()
    self.config = load_app_config(
      "configs/rebot/app_config_sim_known_pose.yaml"
    )
    self.solution = _fake_solution()
    self.robot = _mock_robot()

  def test_both_trees_whole_with_the_doors_gripper(self):
    gripper = _mock_gripper()
    with mock.patch.object(
      open_door, "build_door_gripper", return_value=gripper
    ) as door_gripper:
      opening, closing = open_door.build_door_cycle_nodes(
        self.solution, self.robot, self.config
      )
    door_gripper.assert_called_once_with(
      self.solution, self.config, self.config.door
    )
    self.assertEqual(opening.name, open_door.OPEN_DOOR_NAME)
    self.assertEqual(closing.name, open_door.CLOSE_DOOR_NAME)
    # The whole trees (stop_after swing), each ending at the door's home,
    # park_left, where the cycle starts and ends.
    home = self.config.door.home_joint_configuration
    self.assertEqual(home, "park_left")
    self.assertEqual(home, self.config.cycle.home_joint_configuration)
    for tree in (opening, closing):
      self.assertEqual(tree.children[-1].name, f"Door: go {home}")
    self.assertIn(
      "Door: close on the handle", [c.name for c in opening.children]
    )
    self.assertIn(
      "Door: close on the handle", [c.name for c in closing.children]
    )

  def test_needs_a_door_section(self):
    config = dataclasses.replace(
      self.config,
      cycle=dataclasses.replace(self.config.cycle, with_door=False),
      door=None,
    )
    with self.assertRaisesRegex(ValueError, "no 'door' section"):
      open_door.build_door_cycle_nodes(self.solution, self.robot, config)


class DoorConfigTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.raw = yaml.safe_load(
      pathlib.Path(_REBOT_CONFIG).read_text(encoding="utf-8")
    )

  def _load(self, raw) -> object:
    with tempfile.TemporaryDirectory() as tmp:
      path = pathlib.Path(tmp) / "app_config.yaml"
      path.write_text(yaml.safe_dump(raw), encoding="utf-8")
      return load_app_config(path)

  def test_rebot_door_section(self):
    cfg = load_app_config(_REBOT_CONFIG).door
    self.assertIsInstance(cfg, DoorConfig)
    self.assertEqual(cfg.printer_object_name, "printer")
    self.assertEqual(cfg.hinge_frame_name, "door_hinge_axis")
    self.assertEqual(cfg.grip_frame_name, "handle_grip")
    self.assertEqual(cfg.radial_origin_object_name, "root")
    self.assertEqual(cfg.hinge_joint_name, "door_hinge")
    self.assertEqual(
      cfg.look_joints, (0.6554, 0.1284, 1.5244, -1.1573, 0.9682, -0.3725)
    )
    self.assertLen(cfg.look_joints_fallbacks, 2)
    self.assertEqual(cfg.target_deg, 90.0)
    self.assertEqual(cfg.fallback_deg, (60.0,))
    self.assertEqual(cfg.num_waypoints, 36)
    self.assertTrue(cfg.detect)
    self.assertEqual(cfg.orientation_mode, "RADIAL")
    self.assertEqual(cfg.handle_entity_name, "crank_handle")
    self.assertEqual(cfg.camera_name, "orbbec_camera")
    # The real arm's home, which the sim model and the real_cell layout both
    # name park_left; no close width for the pinch gripper.
    self.assertEqual(cfg.home_joint_configuration, "park_left")
    self.assertIsNone(cfg.close_width_m)
    # 50 mm at the door, short of the stock handle's rail at 90 deg.
    self.assertEqual(cfg.open_width_m, 0.050)
    # Square to the door at 90 deg, from behind: 87 deg clockwise of the
    # hinge-to-bar line (the bar sits 24 mm out from the door).
    self.assertEqual(cfg.end_angle_to_radius_deg, -87.0)

  def test_real_door_section_differs_from_the_sim_only_where_it_should(self):
    sim = load_app_config(_REBOT_CONFIG).door
    real = load_app_config("configs/rebot/app_config_real.yaml").door
    differing = {
      f.name
      for f in dataclasses.fields(DoorConfig)
      if getattr(sim, f.name) != getattr(real, f.name)
    }
    self.assertEqual(
      differing,
      {
        "camera_name",
        "fallback_deg",
        "close_width_m",
        "home_joint_configuration",
        "markers",
      },
    )
    # The real marker 8.5 mm towards the front of the CAD's, measured on the
    # arm; nothing else about it differs.
    (sim_marker,), (real_marker,) = sim.markers, real.markers
    self.assertAlmostEqual(
      real_marker.position[1] - sim_marker.position[1], 0.0085
    )
    self.assertEqual(real_marker.position[0], sim_marker.position[0])
    self.assertEqual(real_marker.position[2], sim_marker.position[2])
    self.assertEqual(real_marker.id, sim_marker.id)
    self.assertEqual(real_marker.quaternion, sim_marker.quaternion)
    self.assertEqual(real.camera_name, "realsense_camera")
    self.assertEqual(real.fallback_deg, ())
    self.assertEqual(real.close_width_m, 0.010)
    self.assertEqual(real.home_joint_configuration, "home")
    self.assertEqual(real.open_width_m, sim.open_width_m)
    # Both let go at 20 deg: the real door's magnet shuts it from 20-40 deg;
    # in sim 0 hits the wrist singularity and 30 blocks home.
    self.assertEqual(sim.close_release_deg, 20.0)
    self.assertEqual(real.close_release_deg, 20.0)

  def test_cells_without_a_door_section_have_none(self):
    for cell in ("omts", "lab_bb_01"):
      with self.subTest(cell=cell):
        self.assertIsNone(
          load_app_config(f"configs/{cell}/app_config.yaml").door
        )

  def test_rebot_values_match_the_door_model(self):
    cfg = load_app_config(_REBOT_CONFIG).door
    self.assertEqual(cfg.marker_size_m, door.MARKER_SIZE_M)
    self.assertEqual(cfg.grip_depth_m, door.GRIP_DEPTH_M)
    self.assertAlmostEqual(cfg.hinge_closed_q, door.Q_UPPER)
    self.assertEqual(
      sorted(m.id for m in cfg.markers), sorted(door.MARKERS.keys())
    )
    for marker in cfg.markers:
      position, rotation = door.marker_in_printer(marker.id, 0.0)
      self.assertSequenceAlmostEqual(marker.position, position, delta=1e-9)
      got = _quaternion_matrix(marker.quaternion)
      for row_got, row_want in zip(got, rotation, strict=True):
        self.assertSequenceAlmostEqual(row_got, row_want, delta=1e-9)

  def test_missing_door_field_fails_loudly(self):
    del self.raw["door"]["target_deg"]
    with self.assertRaisesRegex(KeyError, r"target_deg.*'door'"):
      self._load(self.raw)

  def test_missing_marker_field_fails_loudly(self):
    del self.raw["door"]["markers"][0]["quaternion"]
    with self.assertRaisesRegex(KeyError, r"door\.markers\[0\]"):
      self._load(self.raw)

  def test_optional_fields_take_their_defaults(self):
    for key in (
      "detect",
      "handle_entity_name",
      "orientation_mode",
      "pitch_deg",
      "joint_tightness_rad",
      "frame_prefix",
    ):
      self.raw["door"].pop(key, None)
    cfg = self._load(self.raw).door
    self.assertTrue(cfg.detect)
    self.assertEqual(cfg.handle_entity_name, "crank_handle")
    self.assertEqual(cfg.orientation_mode, "RADIAL")
    self.assertEqual(cfg.azimuth_deg, 0.0)
    self.assertEqual(cfg.joint_tightness_rad, 0.05)
    self.assertEqual(cfg.frame_prefix, "arc")

  def test_fallback_look_poses_load_as_tuples_and_default_to_none(self):
    raw = yaml.safe_load(yaml.safe_dump(self.raw))
    raw["door"].pop("look_joints_fallbacks", None)
    self.assertEqual(self._load(raw).door.look_joints_fallbacks, ())
    self.raw["door"]["look_joints_fallbacks"] = [
      list(_LOOK_B),
      [-1, 0, 0, 0, 0, 0],
    ]
    cfg = self._load(self.raw).door
    self.assertEqual(
      cfg.look_joints_fallbacks, (_LOOK_B, (-1.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    )
    self.assertIsInstance(cfg.look_joints_fallbacks[1][0], float)

  def test_null_door_section_is_none(self):
    self.raw["door"] = None
    self.assertIsNone(self._load(self.raw).door)

  def test_invalid_values_are_rejected(self):
    cfg = dataclasses.replace(
      load_app_config(_REBOT_CONFIG).door, home_joint_configuration=None
    )
    for changes in (
      {"close_width_m": -0.001},
      {"close_width_m": math.inf},
      {"close_width_m": "0.01"},
      {"end_angle_to_radius_deg": 180.5},
      {"end_angle_to_radius_deg": math.inf},
      {"end_angle_to_radius_deg": "-87"},
      {"orientation_mode": "FIXED_AZIMUTH"},  # with the cap
      {"open_width_m": 0.0},
      {"open_width_m": math.inf},
      {"open_width_m": "0.05"},
      {"close_width_m": 0.050, "open_width_m": 0.050},
      {"home_joint_configuration": ""},
      {"home_joint_configuration": 3},
      {"num_waypoints": 0},
      {"num_waypoints": 101},
      {"target_deg": 0.0},
      {"target_deg": 181.0},
      {"fallback_deg": (0.0,)},
      {"orientation_mode": "SIDEWAYS"},
      {"pitch_deg": 90.0},
      {"frame_prefix": "1arc"},
      {"frame_prefix": "arc-1"},
      {"approach_offset_m": 0.0},
      {"markers": ()},
      {"markers": cfg.markers * 2},
      {"look_joints": ()},
      # The opened door joint would go below 0 (90 deg written as q=0).
      {"hinge_closed_q": 1.0},
      # Arc steps above DOOR_MAX_STEP_DEG (10 deg): 90 / 8 = 11.25.
      {"num_waypoints": 8},
      {"target_deg": 90.0, "num_waypoints": 8},
      # Types YAML lets through.
      {"look_joints": 0.5},
      {"look_joints": ("a",) * 6},
      {"fallback_deg": 90.0},
      {"num_waypoints": 45.0},
      {"num_waypoints": True},
      {"detect": "false"},
      {"target_deg": "135"},
      {"hinge_closed_q": None},
      {"handle_entity_name": ""},
      {"handle_entity_name": "printer/crank_handle"},
      {"printer_object_name": "printer/"},
      {"camera_name": 3},
      # NaN passes every range check, inf the sign checks.
      {"hinge_closed_q": math.nan},
      {"hinge_closed_q": math.inf},
      {"joint_tightness_rad": math.nan},
      {"approach_offset_m": math.inf},
      {"grip_depth_m": math.nan},
      {"marker_size_m": math.inf},
      {"target_deg": math.nan},
      {"azimuth_deg": math.inf},
      {"pitch_deg": math.nan},
      {"look_joints": (math.nan,) * 6},
      {"fallback_deg": (90.0, math.inf)},
      # Fallback look poses: as long as look_joints, finite, all different.
      {"look_joints_fallbacks": (_LOOK_B[:5],)},
      {"look_joints_fallbacks": (_LOOK_B + (0.0,),)},
      {"look_joints_fallbacks": (cfg.look_joints,)},
      {"look_joints_fallbacks": (_LOOK_B, _LOOK_C, _LOOK_B)},
      {"look_joints_fallbacks": (_LOOK_B[:5] + (math.nan,),)},
      {"look_joints_fallbacks": _LOOK_B},
      {"look_joints_fallbacks": (("a",) * 6,)},
      {"look_joints_fallbacks": None},
    ):
      with self.subTest(changes=changes):
        with self.assertRaises(ValueError):
          dataclasses.replace(cfg, **changes)
    # The door's own close width and home are optional.
    dataclasses.replace(cfg, close_width_m=0.010, home_joint_configuration="h")
    dataclasses.replace(cfg, open_width_m=None)
    self.assertIsNone(cfg.close_width_m)
    self.assertIsNone(cfg.home_joint_configuration)
    # Without detection, no marker is needed.
    dataclasses.replace(cfg, detect=False, markers=())
    dataclasses.replace(cfg, look_joints_fallbacks=(_LOOK_B, _LOOK_C))
    # The limits themselves are valid: a 10 deg step, a 90 deg door with
    # the SDF's rounded pi/2.
    dataclasses.replace(cfg, target_deg=90.0, num_waypoints=9)
    dataclasses.replace(
      cfg, hinge_closed_q=3.14159, target_deg=180.0, num_waypoints=18
    )
    self.assertEqual(config_lib.DOOR_MAX_STEP_DEG, 10.0)
    self.assertLessEqual(
      cfg.target_deg / cfg.num_waypoints, config_lib.DOOR_MAX_STEP_DEG
    )

  def test_wrong_yaml_types_are_rejected_at_load(self):
    for key, value in (
      ("num_waypoints", 45.0),
      ("detect", "false"),
      ("look_joints", 0.5),
      ("look_joints", [0.1, "x", 0.0, 0.0, 0.0, 0.0]),
      ("hinge_closed_q", "1.5708"),
      ("hinge_closed_q", math.nan),
      ("approach_offset_m", math.inf),
      ("look_joints_fallbacks", [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]),
      ("look_joints_fallbacks", [[0.1, 0.2, 0.3]]),
      ("look_joints_fallbacks", [[0.1, 0.2, 0.3, 0.4, 0.5, math.nan]]),
    ):
      with self.subTest(key=key, value=value):
        raw = yaml.safe_load(yaml.safe_dump(self.raw))
        raw["door"][key] = value
        with self.assertRaises(ValueError):
          self._load(raw)

  def test_bad_markers_are_rejected_at_load(self):
    for change in (
      {"size": 0.08},  # unknown key, as the other sections reject
      {"id": "1"},
      {"id": 1.0},
      {"position": 0.5},
      {"quaternion": [0.0, 0.7071067811865476, "y", 0.0]},
      {"position": [0.084, math.nan, 0.459]},
      # A NaN component passes the unit-norm check.
      {"quaternion": [0.0, 0.7071067811865476, -0.7071067811865476, math.nan]},
    ):
      with self.subTest(change=change):
        raw = yaml.safe_load(yaml.safe_dump(self.raw))
        raw["door"]["markers"][0].update(change)
        with self.assertRaises(ValueError):
          self._load(raw)

  def test_is_immutable(self):
    cfg = load_app_config(_REBOT_CONFIG).door
    with self.assertRaises(dataclasses.FrozenInstanceError):
      cfg.target_deg = 90.0  # type: ignore[misc]


class _FakePrinter:
  joint_entity_names = ["door_hinge", "crank_pivot"]

  def __init__(self, angle_deg: float) -> None:
    self.joint_positions = [1.5708 - math.radians(angle_deg), 0.3]


class OpenDoorRunnerTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.solution = _fake_solution()
    # Closed before the run (the runner checks it), 60 deg after it.
    printer = _FakePrinter(0.0)
    self.solution.world.get_kinematic_object.return_value = printer

    def run(tree):
      del tree
      printer.joint_positions = _FakePrinter(60.0).joint_positions

    self.solution.executive.run.side_effect = run
    patcher = mock.patch.object(
      open_door_bt.deployments, "connect", return_value=self.solution
    )
    self.connect = patcher.start()
    self.addCleanup(patcher.stop)
    # Gazebo (the simulation oracle) shows the same door as the belief.
    gazebo = mock.patch.object(
      open_door_bt.sync_door,
      "gazebo_door_deg",
      side_effect=lambda *args, **kwargs: math.degrees(
        1.5708 - printer.joint_positions[0]
      ),
    )
    gazebo.start()
    self.addCleanup(gazebo.stop)

  def _main(self, *argv: str) -> tuple[int, str]:
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      code = open_door_bt.main(list(argv))
    return code, out.getvalue()

  def test_defaults(self):
    args = open_door_bt.parse_args([])
    self.assertEqual(args.address, "localhost:17080")
    self.assertEqual(args.config, _REBOT_CONFIG)
    self.assertIsNone(args.target_deg)
    self.assertIsNone(args.dump)
    self.assertFalse(args.no_run)

  def test_door_config_overrides_the_target_and_needs_a_door_section(self):
    config = load_app_config(_REBOT_CONFIG)
    self.assertEqual(open_door_bt.door_config(config, 90.0).target_deg, 90.0)
    self.assertIs(open_door_bt.door_config(config, None), config.door)
    with self.assertRaises(SystemExit):
      open_door_bt.door_config(
        load_app_config("configs/omts/app_config.yaml"), None
      )

  def test_dump_writes_the_tree_as_text_proto_without_running(self):
    with tempfile.TemporaryDirectory() as tmp:
      path = os.path.join(tmp, "out", "door.textproto")
      code, out = self._main("--dump", path, "--address", "host:1")
      self.assertEqual(code, 0)
      self.assertIn(path, out)
      tree = text_format.Parse(
        pathlib.Path(path).read_text(encoding="utf-8"),
        behavior_tree_pb2.BehaviorTree(),
      )
    self.connect.assert_called_once_with(address="host:1")
    self.solution.executive.run.assert_not_called()
    self.assertEqual(tree.name, "Open the printer door")
    ids = _skill_ids(tree.root)
    # The gripper opens before the first move, and the belief fingers are
    # set to the door's open width.
    self.assertEqual(ids[0], "ai.intrinsic.control_pinch_gripper")
    self.assertEqual(ids[1], "ai.intrinsic.update_world")
    self.assertEqual(ids[2], "ai.intrinsic.move_robot")
    self.assertEqual(
      set(ids),
      {
        "ai.intrinsic.move_robot",
        "ai.intrinsic.preplan_motion",
        "ai.omts.detect_aruco_markers",
        "ai.intrinsic.update_world",
        "ai.omts.generate_arc_frames",
        "ai.intrinsic.control_pinch_gripper",
      },
    )

  def test_relative_dump_paths_are_relative_to_the_bazel_run_directory(self):
    with mock.patch.dict(os.environ, {"BUILD_WORKING_DIRECTORY": "/work"}):
      self.assertEqual(
        open_door_bt.resolve_output_path("a/b.textproto"),
        pathlib.Path("/work/a/b.textproto"),
      )
      self.assertEqual(
        open_door_bt.resolve_output_path("/abs.textproto"),
        pathlib.Path("/abs.textproto"),
      )

  def test_stop_after_runs_the_tree_cut_short_without_a_door_report(self):
    with mock.patch.object(
      open_door_bt, "build_tree", wraps=open_door_bt.build_tree
    ) as build:
      code, out = self._main("--stop_after", "approach")
    self.assertEqual(code, 0)
    self.assertEqual(build.call_args.args[3], "approach")
    self.solution.executive.run.assert_called_once()
    self.assertIn("Stopped after 'approach', as asked.", out)
    self.assertNotIn("Belief door angle", out)

  def test_a_failed_stop_run_exits_tree_failed(self):
    self.solution.executive.run.side_effect = execution.ExecutionFailedError(
      "no look"
    )
    code, _ = self._main("--stop_after", "locate")
    self.assertEqual(code, open_door_bt.EXIT_TREE_FAILED)

  def test_speed_scale_overrides_the_robot_config(self):
    limits = self.solution.world.rebot.joint_application_limits
    limits.max_velocity.values = [0.5] * 6
    limits.max_acceleration.values = [3.0] * 6
    with mock.patch.object(
      open_door_bt, "build_tree", wraps=open_door_bt.build_tree
    ) as build:
      code, _ = self._main("--speed_scale", "0.5", "--no_run")
    self.assertEqual(code, 0)
    self.assertEqual(build.call_args.args[1].robot.speed_scale, 0.5)

  def test_bad_speed_scales_exit_before_connecting(self):
    for value in ("0", "1.5", "nan", "-0.2"):
      with self.subTest(value=value):
        code, _ = self._main("--speed_scale", value)
        self.assertEqual(code, open_door_bt.EXIT_BAD_ARGS)
    self.connect.assert_not_called()

  def test_no_run_prints_the_outline(self):
    code, out = self._main("--no_run")
    self.assertEqual(code, 0)
    self.solution.executive.run.assert_not_called()
    self.assertIn("Door: the longest swing that can be planned [selector]", out)
    self.assertIn("Door: swing to 90 deg [fallback]", out)
    self.assertIn("[task ai.omts.generate_arc_frames]", out)

  def test_run_executes_one_tree_and_reports_the_belief_door(self):
    code, out = self._main("--target_deg", "60")
    self.assertEqual(code, 0)
    self.solution.executive.run.assert_called_once()
    (tree,) = self.solution.executive.run.call_args.args
    self.assertIsInstance(tree, bt.BehaviorTree)
    arc = self.solution.skills.ai.omts.generate_arc_frames.call_args.kwargs
    self.assertEqual(arc["total_angle_deg"], -60.0)
    self.solution.world.get_kinematic_object.assert_called_with("printer")
    self.assertIn("Belief door angle: 60.0 deg (target 60)", out)

  def test_a_shorter_arc_exits_below_target(self):
    code, out = self._main("--target_deg", "80")
    self.assertEqual(code, open_door_bt.EXIT_BELOW_TARGET)
    self.assertIn("Belief door angle: 60.0 deg (target 80)", out)

  def test_a_failed_run_still_reports_the_door_and_exits_non_zero(self):
    self.solution.executive.run.side_effect = execution.ExecutionFailedError(
      "no swing"
    )
    code, out = self._main()
    self.assertEqual(code, 1)
    self.assertIn("The tree failed", out)
    self.assertIn("Belief door angle: 0.0 deg", out)


def _asset_infos() -> dict[str, asset_pb2.AssetInfo]:
  """The skills' AssetInfo protos (:open_door_skill_asset_infos), by id."""
  root = os.environ.get("TEST_SRCDIR") or "."
  infos = {}
  for dirpath, _, filenames in os.walk(root, followlinks=True):
    for name in filenames:
      if name.endswith(".asset_info.binpb"):
        with open(os.path.join(dirpath, name), "rb") as f:
          info = asset_pb2.AssetInfo.FromString(f.read())
        infos[f"{info.id.package}.{info.id.name}"] = info
  return infos


class _SkillNamespace:
  """solution.skills: ai.<package>.<skill> attribute access."""

  def __init__(self, classes: dict[str, Any]) -> None:
    self.ai = mock.NonCallableMock(spec=["intrinsic", "omts"])
    self.ai.intrinsic = mock.NonCallableMock(spec=[])
    self.ai.omts = mock.NonCallableMock(spec=[])
    # Robot keeps a handle on it; the door tree never calls it.
    self.ai.intrinsic.move_to_contact = mock.NonCallableMock(spec=[])
    for skill_id, cls in classes.items():
      _, package, name = skill_id.split(".")
      setattr(getattr(self.ai, package), name, cls)


class _RealSkillSolution:
  """A solution offline: real generated skill classes, fake world/resources."""

  def __init__(self, infos: dict[str, asset_pb2.AssetInfo]) -> None:
    handles = {}
    for name, capabilities in _RESOURCES.items():
      handle = resource_handle_pb2.ResourceHandle(name=name)
      for capability in capabilities:
        handle.resource_data[capability].SetInParent()
      handles[name] = provided.ResourceHandle(handle)
    self.resources = handles
    self.world = mock.NonCallableMock()
    self.world.list_object_names.return_value = ["rebot", "gripper", "printer"]
    self.world.get_object.return_value = _printer_object(
      "base_link", "door_link", "crank_handle"
    )
    self.world.rebot = object_world_resources.KinematicObject(
      object_world_service_pb2.Object(
        id="rebot_id",
        name="rebot",
        name_is_global_alias=True,
        type=object_world_service_pb2.ObjectType.KINEMATIC_OBJECT,
        object_component=object_world_service_pb2.ObjectComponent(),
        kinematic_object_component=(
          object_world_service_pb2.KinematicObjectComponent()
        ),
      ),
      stub=None,
    )
    classes = {}
    self.skill_infos = {}
    for skill_id, (params, result, slots) in _REAL_SKILLS.items():
      info = infos[skill_id]
      skill_info = skill_generation.SkillInfoImpl(
        id_version=id_pb2.IdVersion(
          id=id_pb2.Id(package=info.id.package, name=info.id.name),
          version="0.0.1",
        ),
        description=skill_id,
        parameter_message_full_name=params,
        return_value_message_full_name=result,
        file_descriptor_set=info.file_descriptor_set,
        default_params=None,
        recommended_config=None,
        resource_selectors={
          slot: equipment_pb2.ResourceSelector(capability_names=caps)
          for slot, caps in slots.items()
        },
        proto_comments={},
        skill_type=provided.SkillType.REGULAR_SKILL,
        type_url_area=skill_utils.INTRINSIC_TYPE_URL_AREA_ASSETS,
      )
      compatible = {}
      for slot, caps in slots.items():
        param = (
          slot + skill_utils.RESOURCE_SLOT_DECONFLICT_SUFFIX
          if slot in skill_info.field_names
          else slot
        )
        compatible[param] = sbl_resources.ResourceListImpl(
          [h for h in handles.values() if set(caps) <= set(h.types)]
        )
      classes[skill_id] = skill_generation.gen_skill_class(
        skill_info, compatible
      )
      self.skill_infos[skill_id] = skill_info
    self.skills = _SkillNamespace(classes)


class OpenDoorTreeWithRealSkillsTest(absltest.TestCase):
  """The tree against the skills' real parameter schemas (no cluster)."""

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.solution = _RealSkillSolution(_asset_infos())
    # No home: the fake world has no named joint configurations.
    cls.door_cfg = dataclasses.replace(
      load_app_config(_REBOT_CONFIG).door,
      look_joints_fallbacks=(),
      home_joint_configuration=None,
    )
    robot = Robot(
      solution=cls.solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
    )
    cls.tree = bt.BehaviorTree(
      name="door",
      root=open_door.build_open_door_tree(
        cls.solution, robot, _mock_gripper(), cls.door_cfg
      ),
    )
    cls.tree.validate_id_uniqueness()
    cls.calls = [
      node.task.call_behavior
      for node in _all_nodes(cls.tree.proto.root)
      if node.HasField("task") and node.task.HasField("call_behavior")
    ]

  def _params(self, call: behavior_call_pb2.BehaviorCall):
    params = self.solution.skill_infos[call.skill_id].create_param_message()
    self.assertTrue(call.parameters.Unpack(params))
    return params

  def test_every_call_is_a_deployed_skill_with_valid_parameters(self):
    self.assertEqual(
      {call.skill_id for call in self.calls}, set(_REAL_SKILLS.keys())
    )
    for call in self.calls:
      fields = (
        self.solution.skill_infos[call.skill_id]
        .parameter_descriptor()
        .fields_by_name
      )
      self._params(call)
      # Only the manifests' slots: move_robot and preplan_motion get the
      # arm's ICON resource in `robot`; the others have none.
      slots = _REAL_SKILLS[call.skill_id][2]
      self.assertEqual(set(call.resources), set(slots))
      for resource in call.resources.values():
        self.assertEqual(resource.handle, "icon")
      for assignment in call.assignments:
        self.assertIn(
          assignment.parameter_path.split("[")[0].split(".")[0], fields
        )

  def _moves(self) -> list[Any]:
    return [
      self._params(c)
      for c in self.calls
      if c.skill_id == "ai.intrinsic.move_robot"
    ]

  def _assert_only_the_handle_contact_is_excluded(self, move) -> None:
    for segment in move.motion_segments:
      settings = segment.collision_settings
      self.assertFalse(settings.disable_collision_checking)
      (rule,) = settings.collision_rules
      self.assertTrue(rule.collision_action.is_excluded)
      (left,) = rule.left
      self.assertEqual(left.object.by_name.object_name, "gripper")
      (right,) = rule.right
      # The handle entity only, never the whole printer.
      self.assertTrue(right.HasField("object_with_filter"))
      self.assertEqual(
        right.object_with_filter.reference.by_name.object_name, "printer"
      )
      self.assertEqual(
        list(right.object_with_filter.entity_filter.entity_names),
        ["crank_handle"],
      )

  def test_the_gripper_opens_before_the_first_move(self):
    root = self.tree.proto.root
    self.assertEqual(root.sequence.children[0].name, "Door: open the gripper")
    self.assertEqual(
      root.sequence.children[1].name,
      "Door: look at the marker and locate the printer",
    )
    self.assertEqual(self.calls[0].skill_id, "ai.intrinsic.move_robot")

  def test_look_is_a_move_to_the_configured_joints(self):
    look = self._params(self.calls[0])
    (segment,) = look.motion_segments
    self.assertSequenceAlmostEqual(
      list(segment.joint_position.joints), list(self.door_cfg.look_joints)
    )
    # ANY: free to route around the printer from wherever the arm starts.
    self.assertEqual(segment.motion_type, segment.ANY)
    # Fully checked: an arm left touching the handle fails here.
    self.assertFalse(segment.HasField("collision_settings"))

  def test_collision_exclusions_only_on_the_moves_touching_the_handle(self):
    look, pregrasp, *touching = self._moves()
    for move in (look, pregrasp):
      for segment in move.motion_segments:
        self.assertFalse(segment.HasField("collision_settings"))
    # grasp, 2 x (swing, back-off after a failed swing), the no-swing
    # back-off, the retreat
    self.assertLen(touching, 7)
    for move in touching:
      self._assert_only_the_handle_contact_is_excluded(move)

  def test_printer_pose_comes_from_the_detection_on_the_blackboard(self):
    detect, write = self.calls[1], self.calls[2]
    self.assertEqual(detect.skill_id, "ai.omts.detect_aruco_markers")
    params = self._params(detect)
    # The SBL turns the camera's resource handle into the dependency's name.
    self.assertEqual(params.camera.name, "orbbec_camera")
    self.assertEmpty(detect.resources)
    self.assertEqual(list(params.marker_ids), [1])
    self.assertAlmostEqual(params.printer_t_marker[0].position.z, 0.476)
    self.assertEqual(write.skill_id, "ai.intrinsic.update_world")
    update = self._params(write).update.update_transform
    self.assertEqual(update.node_b.by_name.object.object_name, "printer")
    (assignment,) = write.assignments
    self.assertEqual(assignment.parameter_path, "update.update_transform.a_t_b")
    self.assertIn(detect.return_value_name, assignment.cel_expression)
    self.assertIn("root_t_printer", assignment.cel_expression)

  def test_arc_frames_parameters(self):
    (call,) = [c for c in self.calls if c.skill_id.endswith("arc_frames")]
    params = self._params(call)
    self.assertEqual(
      params.pivot_frame.by_name.frame.frame_name, "door_hinge_axis"
    )
    self.assertEqual(params.grip_frame.by_name.frame.frame_name, "handle_grip")
    self.assertEqual(
      params.radial_origin_frame.by_name.object.object_name, "root"
    )
    self.assertEqual(params.total_angle_deg, -90.0)
    self.assertEqual(params.num_waypoints, 36)
    self.assertEqual(params.orientation.mode, 0)  # RADIAL
    self.assertTrue(params.orientation.HasField("end_angle_to_radius_deg"))
    self.assertEqual(params.orientation.end_angle_to_radius_deg, -87.0)
    self.assertEqual(params.frame_prefix, "door_arc")

  def test_swings_and_belief_door_updates(self):
    moves = self._moves()
    # look, pre-grasp, grasp, 2 x (swing, back-off after a failed swing),
    # the no-swing back-off, the retreat.
    self.assertLen(moves, 9)
    swings = moves[3:7:2]
    self.assertEqual([len(p.motion_segments) for p in swings], [36, 24])
    for swing in swings:
      # JOINT, not LINEAR: a LINEAR swing stalls at about 48-63 deg.
      for i, segment in enumerate(swing.motion_segments):
        self.assertEqual(segment.motion_type, segment.JOINT)
        self.assertEqual(
          segment.cartesian_pose.target_frame.by_name.frame.frame_name,
          f"door_arc_wp_{i:02d}",
        )
      self.assertGreater(
        swing.curve_parameters.joint_blending.desired_tightness_rad, 0.0
      )
      self._assert_only_the_handle_contact_is_excluded(swing)
    for back_off in moves[4:8:2]:
      (segment,) = back_off.motion_segments
      self.assertAlmostEqual(
        segment.relative_cartesian_pose.relative_pose.position.z, -0.06
      )
    joints = [
      self._params(c).update.update_object_joint
      for c in self.calls
      if c.skill_id == "ai.intrinsic.update_world"
      and self._params(c).update.HasField("update_object_joint")
    ]
    self.assertEqual([j.joint_name for j in joints], ["door_hinge"] * 2)
    for joint, angle in zip(joints, (90, 60), strict=True):
      self.assertAlmostEqual(
        joint.joint_position, 1.5708 - math.radians(angle), places=9
      )

  def test_each_swing_is_preplanned_with_its_exact_parameters(self):
    # In each Selector branch the condition (preplan) precedes its swing.
    preplans = [
      i
      for i, c in enumerate(self.calls)
      if c.skill_id == "ai.intrinsic.preplan_motion"
    ]
    self.assertLen(preplans, 2)
    for i in preplans:
      (step,) = self._params(self.calls[i]).skills
      swing = self.calls[i + 1]
      self.assertEqual(swing.skill_id, "ai.intrinsic.move_robot")
      self.assertEqual(
        step.move_robot.SerializeToString(deterministic=True),
        self._params(swing).SerializeToString(deterministic=True),
      )
    selector = self.tree.proto.root.sequence.children[6].selector
    *branches, give_up = selector.branches
    self.assertLen(branches, 2)
    self.assertEqual(give_up.condition.blackboard.cel_expression, "true")
    for branch in branches:
      self.assertEqual(
        branch.condition.behavior_tree.root.task.call_behavior.skill_id,
        "ai.intrinsic.preplan_motion",
      )

  def test_each_look_pose_writes_the_pose_its_own_detection_measured(self):
    robot = Robot(
      solution=self.solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
    )
    cfg = dataclasses.replace(
      self.door_cfg, look_joints_fallbacks=(_LOOK_B, _LOOK_C)
    )
    tree = bt.BehaviorTree(
      name="door",
      root=open_door.build_open_door_tree(
        self.solution, robot, _mock_gripper(), cfg
      ),
    )
    tree.validate_id_uniqueness()
    look = tree.proto.root.sequence.children[1]
    tries = [t.node for t in look.fallback.tries]
    self.assertLen(tries, 4)
    self.assertTrue(tries[-1].HasField("fail"))
    keys = []
    for attempt, pose in zip(
      tries[:-1], (cfg.look_joints, _LOOK_B, _LOOK_C), strict=True
    ):
      move, locate = attempt.sequence.children
      (segment,) = self._params(move.task.call_behavior).motion_segments
      self.assertSequenceAlmostEqual(
        list(segment.joint_position.joints), list(pose)
      )
      detect, write = (c.task.call_behavior for c in locate.sequence.children)
      self.assertEqual(detect.skill_id, "ai.omts.detect_aruco_markers")
      self.assertEqual(write.skill_id, "ai.intrinsic.update_world")
      (assignment,) = write.assignments
      self.assertIn(detect.return_value_name, assignment.cel_expression)
      keys.append(detect.return_value_name)
    # A later try never reads an earlier try's (failed) detection.
    self.assertLen(set(keys), 3)

  def test_a_misspelled_handle_entity_fails_at_build_time(self):
    robot = Robot(
      solution=self.solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
    )
    cfg = dataclasses.replace(self.door_cfg, handle_entity_name="crank_handel")
    with self.assertRaisesRegex(ValueError, "no entity 'crank_handel'"):
      open_door.build_open_door_tree(self.solution, robot, _mock_gripper(), cfg)


def _close_swing_calls(robot: mock.MagicMock) -> list[Any]:
  """The robot's blended-move calls that are closing swings."""
  return [
    c
    for c in robot.build_move_blended_cartesian_task.call_args_list
    if c.kwargs["name"].startswith("Door: swing closed to")
  ]


def _belief_door_writes(solution: mock.MagicMock) -> list[float]:
  """The belief door angles (deg open) the tree's update_world calls write."""
  angles = []
  for c in solution.skills.ai.intrinsic.update_world.call_args_list:
    update = c.kwargs["update"]
    if update.HasField("update_object_joint"):
      angles.append(
        round(
          math.degrees(1.5708 - update.update_object_joint.joint_position), 6
        )
      )
  return angles


class CloseDoorTreeTest(absltest.TestCase):
  """The closing tree: the opening's grasp at the stop, its arc backwards."""

  def setUp(self):
    super().setUp()
    self.door_cfg = dataclasses.replace(
      load_app_config(_REBOT_CONFIG).door, home_joint_configuration=None
    )
    self.real_cfg = dataclasses.replace(
      load_app_config("configs/rebot/app_config_real.yaml").door,
      home_joint_configuration=None,
    )
    self.solution = _fake_solution()
    self.robot = _mock_robot()
    self.gripper = _mock_gripper()

  def _build(self, door_cfg=None, **kwargs) -> bt.Sequence:
    return open_door.build_close_door_tree(
      self.solution,
      self.robot,
      self.gripper,
      door_cfg or self.door_cfg,
      **kwargs,
    )

  def test_top_level_steps_in_order(self):
    root = self._build()
    self.assertEqual(root.name, "Close the printer door")
    self.assertEqual(
      [child.name for child in root.children],
      [
        "Door: open the gripper",
        "Door: the opening's arc frames, the arm still",
        "Door: move to the closing pre-grasp (ANY)",
        "Door: move to the grasp (4 points, JOINT)",
        "Door: close on the handle",
        "Door: swing closed to 20 deg if it can be planned",
        "Door: release the handle",
        "Door: retreat 6.0 cm (-Z tool)",
      ],
    )
    # No look and no locate: at the stop the marker faces sideways.
    self.solution.skills.ai.omts.detect_aruco_markers.assert_not_called()
    self.robot.build_move_joint_task.assert_not_called()

  def test_frames_are_the_openings_generated_with_the_belief_door_closed(self):
    root = self._build()
    frames_step = root.children[1]
    self.assertEqual(
      [child.name for child in frames_step.children],
      [
        "Door: belief door closed, for the frames",
        "Door: generate the arc frames (90 deg, 36 waypoints)",
        "Door: belief door back at 90 deg",
      ],
    )
    # The skill reads the grip point from the belief door: closed for the
    # call, the frames are exactly the opening's.
    arc = self.solution.skills.ai.omts.generate_arc_frames.call_args.kwargs
    self.assertEqual(arc["total_angle_deg"], -90.0)
    self.assertEqual(arc["num_waypoints"], 36)
    # closed, back at the stop, then the release angle after the swing
    self.assertEqual(_belief_door_writes(self.solution), [0.0, 90.0, 20.0])

  def test_the_grasp_is_the_openings_last_waypoint_from_its_retreat(self):
    self._build()
    (pregrasp,) = self.robot.build_move_cartesian_task.call_args_list
    self.assertEqual(pregrasp.kwargs["target_frame_name"], "door_arc_retreat")
    self.assertEqual(pregrasp.kwargs["target_object_name"], "root")
    self.assertEqual(pregrasp.kwargs["motion_type"], "ANY")
    # The pre-grasp does not touch the handle: fully checked.
    self.assertIsNone(pregrasp.kwargs.get("excluded_collision_pairs"))
    approach = self.robot.build_move_blended_cartesian_task.call_args_list[0]
    self.assertEqual(approach.args[0], [("root", "door_arc_wp_35")] * 4)
    self.assertEqual(approach.kwargs["motion_type"], "JOINT")
    self.assertEqual(approach.kwargs["excluded_collision_pairs"], _CONTACT)
    self.assertIsNone(approach.kwargs["target_frame_offsets"][-1])

  def test_the_swing_runs_the_openings_waypoints_backwards(self):
    for cfg, last, count in (
      (self.real_cfg, "door_arc_wp_07", 28),  # let go at 20 deg
      (
        dataclasses.replace(self.door_cfg, close_release_deg=0.0),
        "door_arc_grasp",
        36,
      ),  # pushed shut
    ):
      with self.subTest(release=cfg.close_release_deg):
        self.robot = _mock_robot()
        self._build(cfg)
        (swing,) = _close_swing_calls(self.robot)
        frames = swing.args[0]
        self.assertLen(frames, count)
        self.assertEqual(frames[0], ("root", "door_arc_wp_34"))
        self.assertEqual(frames[-1], ("root", last))
        self.assertEqual(swing.kwargs["motion_type"], "JOINT")
        self.assertEqual(swing.kwargs["excluded_collision_pairs"], _CONTACT)
        self.assertEqual(swing.kwargs["joint_tightness_rad"], 0.05)

  def test_close_swing_frames(self):
    def frames(target, n, release):
      cfg = dataclasses.replace(
        self.door_cfg,
        target_deg=target,
        num_waypoints=n,
        fallback_deg=(),
        close_release_deg=release,
      )
      return open_door.close_swing_frames(cfg)

    self.assertEqual(
      frames(90.0, 36, 85.0), ["door_arc_wp_34", "door_arc_wp_33"]
    )
    self.assertEqual(frames(90.0, 36, 87.5), ["door_arc_wp_34"])
    # waypoints at 10 and 20 deg; the grasp at 20
    self.assertEqual(frames(20.0, 2, 0.0), ["door_arc_wp_00", "door_arc_grasp"])
    self.assertEqual(frames(20.0, 2, 10.0), ["door_arc_wp_00"])
    self.assertEqual(frames(10.0, 1, 0.0), ["door_arc_grasp"])
    self.assertEqual(
      open_door.close_grasp_frame_name(self.door_cfg), "door_arc_wp_35"
    )

  def test_the_swing_runs_only_if_its_preplan_succeeds(self):
    root = self._build(self.real_cfg)
    branch = root.children[5]
    self.assertIsInstance(branch, bt.Branch)
    self.assertEqual(
      branch.name, "Door: swing closed to 20 deg if it can be planned"
    )
    (preplan,) = self.robot.build_preplan_task.call_args_list
    swing = branch.then_child.tries[0].node.children[0]
    self.assertIs(preplan.args[0], swing)
    self.assertEqual(
      branch.if_condition.tree.root.name,
      "Door: plan the swing closed to 20 deg",
    )
    # A failure while running: release, back off along -Z, fail.
    give_up = branch.then_child.tries[1].node
    self.assertEqual(
      [child.name for child in give_up.children],
      [
        "Door: release the handle (closing swing failed)",
        "Door: back off the handle (closing swing failed)",
        "Door: not closed (closing swing failed)",
      ],
    )
    # Nothing plannable: back from the closing grasp through the approach's
    # points, the door untouched.
    nothing = branch.else_child
    self.assertEqual(
      [child.name for child in nothing.children],
      [
        "Door: release the handle (no closing swing plannable)",
        "Door: back off the handle (no closing swing plannable)",
        "Door: not closed (no closing swing plannable)",
      ],
    )
    (back_off,) = [
      c
      for c in self.robot.build_move_blended_cartesian_task.call_args_list
      if c.kwargs["name"]
      == "Door: back off the handle (no closing swing plannable)"
    ]
    self.assertEqual(back_off.args[0], [("root", "door_arc_wp_35")] * 4)
    self.assertEqual(
      [o[0][2] for o in back_off.kwargs["target_frame_offsets"]],
      [-0.015, -0.03, -0.045, -0.06],
    )

  def test_stop_after_approach_backs_off_open_and_goes_home(self):
    cfg = dataclasses.replace(self.door_cfg, home_joint_configuration="home")
    root = self._build(cfg, stop_after="approach")
    self.assertEqual(
      [child.name for child in root.children][2:],
      [
        "Door: move to the closing pre-grasp (ANY)",
        "Door: move to the grasp (4 points, JOINT)",
        "Door: back off the handle (stop after approach)",
        "Door: go home (stop after approach)",
      ],
    )
    self.gripper.build_close_task.assert_not_called()
    self.assertEmpty(_close_swing_calls(self.robot))
    _, back_off = self.robot.build_move_blended_cartesian_task.call_args_list
    self.assertEqual(back_off.args[0], [("root", "door_arc_wp_35")] * 4)

  def test_the_whole_tree_ends_at_home(self):
    cfg = dataclasses.replace(self.door_cfg, home_joint_configuration="home")
    root = self._build(cfg)
    self.assertEqual(root.children[-1].name, "Door: go home")
    home = self.robot.build_move_joint_task.call_args_list[-1]
    self.assertEqual(home.kwargs["motion_type"], "ANY")

  def test_an_unknown_stop_point_is_refused(self):
    with self.assertRaisesRegex(ValueError, "stop_after"):
      self._build(stop_after="locate")

  def test_the_opening_tree_is_unchanged_by_the_shared_helpers(self):
    root = open_door.build_open_door_tree(
      self.solution, self.robot, self.gripper, self.door_cfg
    )
    self.assertEqual(root.children[-1].name, "Door: retreat 6.0 cm (-Z tool)")
    approach = self.robot.build_move_blended_cartesian_task.call_args_list[0]
    self.assertEqual(approach.args[0], [("root", "door_arc_grasp")] * 4)


class DoorRestTest(absltest.TestCase):
  """door.rest_after_open_deg / rest_after_close_deg: the belief door where
  the real hinge leaves it once the arm has let go and backed off."""

  def setUp(self):
    super().setUp()
    self.door_cfg = dataclasses.replace(
      load_app_config(_REBOT_CONFIG).door,
      look_joints_fallbacks=(),
      rest_after_open_deg=90.0,
      rest_after_close_deg=0.0,
    )
    self.solution = _fake_solution()
    self.robot = _mock_robot()
    self.gripper = _mock_gripper()

  def _names(self, root):
    return [child.name for child in root.children]

  def test_opening_sets_the_door_at_its_stop_after_the_back_off(self):
    root = open_door.build_open_door_tree(
      self.solution, self.robot, self.gripper, self.door_cfg
    )
    self.assertEqual(
      self._names(root)[-4:],
      [
        "Door: release the handle",
        "Door: retreat 6.0 cm (-Z tool)",
        "Door: the hinge leaves the door at 90 deg",
        "Door: go park_left",
      ],
    )
    # The swing's own record (90, or a fallback's 60), then the rest.
    self.assertEqual(_belief_door_writes(self.solution)[-1], 90.0)

  def test_closing_shuts_the_door_after_the_back_off(self):
    root = open_door.build_close_door_tree(
      self.solution, self.robot, self.gripper, self.door_cfg
    )
    self.assertEqual(
      self._names(root)[-3:],
      [
        "Door: retreat 6.0 cm (-Z tool)",
        "Door: the hinge leaves the door at 0 deg",
        "Door: go park_left",
      ],
    )
    # closed for the frames, back at the stop, the release, then shut
    self.assertEqual(_belief_door_writes(self.solution), [0.0, 90.0, 20.0, 0.0])

  def test_none_keeps_the_trees_as_they_were(self):
    cfg = dataclasses.replace(
      self.door_cfg, rest_after_open_deg=None, rest_after_close_deg=None
    )
    for build in (
      open_door.build_open_door_tree,
      open_door.build_close_door_tree,
    ):
      root = build(self.solution, self.robot, self.gripper, cfg)
      self.assertNotIn("hinge leaves", " ".join(self._names(root)))

  def test_rest_angles_are_checked(self):
    for name in ("rest_after_open_deg", "rest_after_close_deg"):
      for bad in (-1.0, 91.0, "90", float("nan")):
        with self.subTest(name=name, bad=bad):
          with self.assertRaisesRegex(ValueError, f"door.{name}"):
            dataclasses.replace(self.door_cfg, **{name: bad})


class CloseReleaseConfigTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.door_cfg = load_app_config(_REBOT_CONFIG).door

  def test_the_release_must_be_a_waypoint_below_the_target(self):
    for release in (0.0, 2.5, 10.0, 87.5):
      with self.subTest(release=release):
        cfg = dataclasses.replace(self.door_cfg, close_release_deg=release)
        self.assertEqual(cfg.close_release_deg, release)
        open_door.check_close_release(cfg)
    # DoorConfig itself refuses only what no tree could use.
    for release, message in (
      (-2.5, "close_release_deg must not be negative"),
      (float("nan"), "close_release_deg must be finite"),
      ("10", "close_release_deg must be a number"),
    ):
      with self.subTest(release=release):
        with self.assertRaisesRegex(ValueError, message):
          dataclasses.replace(self.door_cfg, close_release_deg=release)
    # The closing tree checks the rest.
    for release, message in (
      (90.0, "close_release_deg must be in"),
      (11.0, "on one of the arc's waypoints"),
    ):
      with self.subTest(release=release):
        cfg = dataclasses.replace(self.door_cfg, close_release_deg=release)
        with self.assertRaisesRegex(ValueError, message):
          open_door.check_close_release(cfg)
        with self.assertRaisesRegex(ValueError, message):
          open_door.build_close_door_tree(
            _fake_solution(), _mock_robot(), _mock_gripper(), cfg
          )

  def test_the_opening_may_override_the_target_of_a_cell_with_a_release(self):
    # open_door_bt --target_deg on the real cell (release 20 deg): the
    # release is not on these arcs' waypoints, or above them, and only the
    # closing tree needs it to be.
    real = load_app_config("configs/rebot/app_config_real.yaml")
    self.assertEqual(real.door.close_release_deg, 20.0)
    for target in (10.0, 50.0, 70.0, 75.0, 85.0):
      with self.subTest(target=target):
        cfg = open_door_bt.door_config(real, target)
        self.assertEqual(cfg.target_deg, target)


class CloseDoorRunnerTest(absltest.TestCase):
  def setUp(self):
    super().setUp()
    self.solution = _fake_solution()
    # Open at its stop before the run, at the release angle after it.
    printer = _FakePrinter(90.0)
    self.solution.world.get_kinematic_object.return_value = printer

    def run(tree):
      del tree
      printer.joint_positions = _FakePrinter(20.0).joint_positions

    self.solution.executive.run.side_effect = run
    self.printer = printer
    patcher = mock.patch.object(
      close_door_bt.deployments, "connect", return_value=self.solution
    )
    self.connect = patcher.start()
    self.addCleanup(patcher.stop)
    gazebo = mock.patch.object(
      close_door_bt.sync_door,
      "gazebo_door_deg",
      side_effect=lambda *args, **kwargs: math.degrees(
        1.5708 - printer.joint_positions[0]
      ),
    )
    gazebo.start()
    self.addCleanup(gazebo.stop)

  def _main(self, *argv: str) -> tuple[int, str]:
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
      code = close_door_bt.main(list(argv))
    return code, out.getvalue()

  def test_run_closes_and_reports_against_the_release(self):
    code, out = self._main()
    self.assertEqual(code, 0)
    self.solution.executive.run.assert_called_once()
    self.assertIn("Belief door angle: 20.0 deg (release at 20)", out)

  def test_a_door_not_at_its_stop_is_refused(self):
    self.printer.joint_positions = _FakePrinter(40.0).joint_positions
    code, out = self._main()
    self.assertEqual(code, close_door_bt.EXIT_REFUSED)
    self.solution.executive.run.assert_not_called()
    self.assertIn("40.0 deg open", out)

  def test_a_real_cell_needs_both_flags(self):
    self.solution.is_simulated = False
    for flags in ((), ("--allow_real",), ("--door_is_open",)):
      with self.subTest(flags=flags):
        code, _ = self._main(*flags)
        self.assertEqual(code, close_door_bt.EXIT_REFUSED)
    self.solution.executive.run.assert_not_called()
    code, out = self._main("--allow_real", "--door_is_open")
    self.assertEqual(code, 0)
    self.assertIn("going by --door_is_open", out)

  def test_release_override_and_a_door_left_above_it(self):
    def run(tree):
      del tree
      self.printer.joint_positions = _FakePrinter(85.0).joint_positions

    self.solution.executive.run.side_effect = run
    code, out = self._main("--release_deg", "80")
    self.assertEqual(code, close_door_bt.EXIT_ABOVE_RELEASE)
    self.assertIn("release at 80", out)
    code, out = self._main("--release_deg", "81")
    self.assertEqual(code, close_door_bt.EXIT_SETUP_FAILED)
    self.assertIn("waypoints", out)

  def test_stop_after_approach_skips_the_report(self):
    code, out = self._main("--stop_after", "approach")
    self.assertEqual(code, 0)
    self.assertIn("Stopped after 'approach', as asked.", out)
    self.assertNotIn("Belief door angle", out)

  def test_no_run_prints_the_outline(self):
    code, out = self._main("--no_run")
    self.assertEqual(code, 0)
    self.solution.executive.run.assert_not_called()
    self.assertIn(
      "Door: swing closed to 20 deg if it can be planned [branch]", out
    )

  def test_bad_flags_exit_before_connecting(self):
    for flags in (("--speed_scale", "0"), ("--open_tol_deg", "9")):
      with self.subTest(flags=flags):
        code, _ = self._main(*flags)
        self.assertEqual(code, close_door_bt.EXIT_BAD_ARGS)
    self.connect.assert_not_called()


class CloseDoorTreeWithRealSkillsTest(absltest.TestCase):
  """The closing tree against the skills' real parameter schemas."""

  def test_every_call_is_a_deployed_skill_with_valid_parameters(self):
    solution = _RealSkillSolution(_asset_infos())
    door_cfg = dataclasses.replace(
      load_app_config("configs/rebot/app_config_real.yaml").door,
      home_joint_configuration=None,
    )
    robot = Robot(
      solution=solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
    )
    tree = bt.BehaviorTree(
      name="close",
      root=open_door.build_close_door_tree(
        solution, robot, _mock_gripper(), door_cfg
      ),
    )
    tree.validate_id_uniqueness()
    calls = [
      node.task.call_behavior
      for node in _all_nodes(tree.proto.root)
      if node.HasField("task") and node.task.HasField("call_behavior")
    ]
    self.assertEqual(
      {call.skill_id for call in calls},
      {
        "ai.intrinsic.update_world",
        "ai.omts.generate_arc_frames",
        "ai.intrinsic.move_robot",
        "ai.intrinsic.preplan_motion",
      },
    )
    for call in calls:
      params = solution.skill_infos[call.skill_id].create_param_message()
      self.assertTrue(call.parameters.Unpack(params))
      if call.skill_id == "ai.intrinsic.move_robot":
        for segment in params.motion_segments:
          self.assertFalse(
            segment.collision_settings.disable_collision_checking
          )


class ClosingPlanWithRealSkillsTest(absltest.TestCase):
  """The closing plan is of exactly the guide's move_robot calls."""

  def test_plan_and_guide_have_byte_equal_move_parameters(self):
    solution = _RealSkillSolution(_asset_infos())
    door_cfg = load_app_config(_REBOT_CONFIG).door
    robot = Robot(
      solution=solution,
      config=RobotConfig(
        arm_part_name="rebot",
        tool_object_name="gripper",
        tool_frame_name="tool_frame",
      ),
    )
    angles = {"start_deg": 100.0, "release_deg": 6.0, "waypoints": 41}
    plan = open_door.build_plan_guide_tree(robot, door_cfg, **angles)
    guide = open_door.build_guide_door_tree(
      solution, robot, _mock_gripper(), door_cfg, **angles
    )

    def params(call):
      message = solution.skill_infos[call.skill_id].create_param_message()
      self.assertTrue(call.parameters.Unpack(message))
      return message

    plan_call = plan.proto.task.call_behavior
    self.assertEqual(plan_call.skill_id, "ai.intrinsic.preplan_motion")
    planned = [
      step.move_robot.SerializeToString(deterministic=True)
      for step in params(plan_call).skills
    ]
    run = [
      params(node.task.call_behavior).SerializeToString(deterministic=True)
      for node in _all_nodes(
        bt.BehaviorTree(name="guide", root=guide).proto.root
      )
      if node.HasField("task")
      and node.task.call_behavior.skill_id == "ai.intrinsic.move_robot"
    ]
    self.assertLen(run, 2)  # the grasp, then the arc
    self.assertEqual(planned, run)


def _all_nodes(
  node: behavior_tree_pb2.BehaviorTree.Node,
) -> list[behavior_tree_pb2.BehaviorTree.Node]:
  nodes = [node]
  for child in _child_nodes(node):
    nodes += _all_nodes(child)
  return nodes


if __name__ == "__main__":
  absltest.main()
